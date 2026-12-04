package sifive.blocks.inclusivecache

import chisel3._
import chisel3.util._
import freechips.rocketchip.diplomacy.AddressSet
import freechips.rocketchip.util._

/** L2PageAhead (struct design, l2): an L2-internal, page-bounded, tagged next-N-line prefetcher, one engine per L2
  * shared by its banks (consecutive lines live in different banks). It fills only the L2: a prefetch enters its bank
  * as a Hint PREFETCH_READ with control.prefetch (SinkX's prefetch queue), never sends a D, does nothing on a hit and
  * fills like a Hint on a miss. Every input and output is registered (inputs here, outputs from the bank queues).
  *
  *  - Training: each bank's registered event -- a core / L1D-prefetch / Get lookup miss, or the first use of a line
  *    this engine prefetched (PrefetchUseTracker) -- one per cycle, round-robin over the banks (the rest are dropped).
  *    StreamAhead's Hints never train it.
  *  - Page table: `pages` entries, fully associative on the physical 4 KiB page, true LRU. Each holds seen (lines
  *    trained or prefetched), ptr (the next offset to issue; nLines = past the page) and lim (the issue limit). An event
  *    at offset o with degree N: allocate the page if absent (seen = 0, ptr = o + 1, lim = o); seen(o) := 1;
  *    lim := max(lim, min(o + N, nLines - 1)); ptr := max(ptr, o + 1). An ascending sweep stays N lines ahead, in any
  *    touch order.
  *  - Issue: one entry per cycle with ptr <= lim, rotating; picked a cycle ahead and re-checked on the entry's current
  *    state. A seen line is stepped over; an unseen one is queued to its bank (when that queue has room; otherwise the
  *    entry waits) and marked seen. Prefetches never leave the page.
  *  - Throttle: every epochFills internal fills (all banks), N halves when fewer than lowUses first uses of internal
  *    lines came in the epoch, and doubles (up to `degree`) when at least highUses did; at N = 0 the table still
  *    trains, and after probeEvents training events N returns to 1.
  *
  * @param bankSets each bank's address sets (its inner edge's managers): a prefetch goes to the bank containing it
  */
class L2PageAhead(pp: L2PageAheadParams, nBanks: Int, addrBits: Int, blockBytes: Int, bankSets: Seq[Seq[AddressSet]])
  extends Module
{
  require (nBanks >= 1 && bankSets.size == nBanks && bankSets.forall(_.nonEmpty), "L2PageAhead: one address list per bank")
  val lineBits = log2Ceil(blockBytes)
  val pageBits = 12                    // 4 KiB pages
  val offBits  = pageBits - lineBits   // a line's offset in its page
  val nLines   = 1 << offBits
  val pnBits   = addrBits - pageBits   // physical page number
  require (isPow2(blockBytes) && offBits >= 1 && pnBits >= 1, "L2PageAhead: lines must be smaller than the 4 KiB page")
  val n       = pp.pages
  val degBits = log2Ceil(pp.degree + 1)

  val io = IO(new Bundle {
    val train = Input(Vec(nBanks, Valid(UInt(addrBits.W)))) // each bank's training event (a line address)
    val fills = Input(Vec(nBanks, Bool()))                  // each bank's internal-prefetch fill
    val uses  = Input(Vec(nBanks, UInt(2.W)))               // each bank's first uses of internal lines
    val pf    = Vec(nBanks, Decoupled(UInt(addrBits.W)))    // prefetch line addresses per bank (bank queue outputs)
  })

  // ---- inputs, registered ----
  val trV = RegInit(VecInit(Seq.fill(nBanks)(false.B)))
  val trA = Reg(Vec(nBanks, UInt(addrBits.W)))
  val fiR = RegInit(VecInit(Seq.fill(nBanks)(false.B)))
  val usR = RegInit(VecInit(Seq.fill(nBanks)(0.U(2.W))))
  for (b <- 0 until nBanks) {
    trV(b) := io.train(b).valid
    trA(b) := io.train(b).bits
    fiR(b) := io.fills(b)
    usR(b) := io.uses(b)
  }

  // Round-robin one-hot pick (the bank scheduler's MSHR arbiter): the lowest request above the last winner, else the
  // lowest request
  def robin(req: UInt, filter: UInt, w: Int): UInt = {
    val r2 = Cat(req, req & filter)
    val s2 = ~(leftOR(r2) << 1) & r2
    s2(2 * w - 1, w) | s2(w - 1, 0)
  }

  // ---- one training event per cycle ----
  val evReq    = trV.asUInt
  val evFilter = RegInit(0.U(nBanks.W))
  val evSel    = robin(evReq, evFilter, nBanks)
  when (evReq.orR) { evFilter := ~rightOR(evSel) }
  val evV    = evReq.orR
  val evA    = Mux1H(evSel, trA)
  val evPage = evA(addrBits - 1, pageBits)
  val evOff  = evA(pageBits - 1, lineBits)

  // ---- the degree and the event's limits ----
  val degree   = RegInit(pp.degree.U(degBits.W))
  val evLimSum = evOff +& degree                                                  // offBits + 1 bits
  val evLimSat = Mux(evLimSum > (nLines - 1).U, (nLines - 1).U, evLimSum)
  val evLim    = evLimSat(offBits - 1, 0)
  val evPtr    = evOff +& 1.U                                                     // offBits + 1 bits

  // ---- page table ----
  val valid = RegInit(VecInit(Seq.fill(n)(false.B)))
  val page  = Reg(Vec(n, UInt(pnBits.W)))
  val seen  = Reg(Vec(n, UInt(nLines.W)))
  val ptr   = Reg(Vec(n, UInt((offBits + 1).W)))
  val lim   = Reg(Vec(n, UInt(offBits.W)))
  val lru   = new TrueLRU(n)

  val hitVec   = VecInit((0 until n).map(i => valid(i) && page(i) === evPage)).asUInt
  val evHit    = hitVec.orR
  val victimOH = Mux(valid.asUInt.andR, UIntToOH(lru.way, n), PriorityEncoderOH(~valid.asUInt))
  val evOH     = Mux(evHit, hitVec, victimOH)
  when (evV) { lru.access(OHToUInt(evOH)) }

  // ---- issue, stage 1: pick a candidate entry (ptr <= lim), rotating ----
  val cand     = VecInit((0 until n).map(i => valid(i) && ptr(i) <= lim(i))).asUInt
  val isFilter = RegInit(0.U(n.W))
  val isSel    = robin(cand, isFilter, n)
  when (cand.orR) { isFilter := ~rightOR(isSel) }
  val s2V  = RegNext(cand.orR, false.B)
  val s2OH = RegNext(isSel, 0.U(n.W))

  // ---- issue, stage 2: the picked entry on its current state ----
  val queues = Seq.fill(nBanks) { Module(new Queue(UInt(addrBits.W), pp.bankQueue)) }
  val s2Valid = Mux1H(s2OH, valid)
  val s2Ptr   = Mux1H(s2OH, ptr)
  val s2Lim   = Mux1H(s2OH, lim)
  val s2Page  = Mux1H(s2OH, page)
  val s2Seen  = Mux1H(s2OH, seen)
  val s2Off   = s2Ptr(offBits - 1, 0)
  val s2Go    = s2V && s2Valid && s2Ptr <= s2Lim
  val s2Dup   = s2Seen(s2Off)
  val s2Line  = Cat(s2Page, s2Off, 0.U(lineBits.W))
  val s2Bank  = VecInit(bankSets.map(s => s.map(_.contains(s2Line)).reduce(_ || _))).asUInt
  val s2Room  = (s2Bank & VecInit(queues.map(_.io.enq.ready)).asUInt).orR
  val s2Enq   = s2Go && !s2Dup && s2Room
  val s2Step  = s2Go && (s2Dup || s2Room || !s2Bank.orR) // a line in no bank is dropped
  queues.zipWithIndex.foreach { case (q, b) =>
    q.io.enq.valid := s2Enq && s2Bank(b)
    q.io.enq.bits  := s2Line
    io.pf(b) <> q.io.deq
  }

  // ---- entry updates: an event and an issue step may meet on one entry (an allocation replaces it) ----
  for (i <- 0 until n) {
    val step     = s2Step && s2OH(i)
    val ptrNow   = ptr(i)
    val ptrStep  = Mux(step, ptrNow + 1.U, ptrNow)
    val seenStep = Mux(step, seen(i) | UIntToOH(ptrNow(offBits - 1, 0), nLines), seen(i))
    when (evV && evOH(i)) {
      when (evHit) {
        seen(i) := seenStep | UIntToOH(evOff, nLines)
        ptr(i)  := Mux(ptrStep > evPtr, ptrStep, evPtr)
        lim(i)  := Mux(lim(i) > evLim, lim(i), evLim)
      } .otherwise {
        valid(i) := true.B
        page(i)  := evPage
        seen(i)  := UIntToOH(evOff, nLines)
        ptr(i)   := evPtr
        lim(i)   := evLim
      }
    } .elsewhen (step) {
      seen(i) := seenStep
      ptr(i)  := ptrStep
    }
  }

  // ---- throttle (accuracy feedback, FDP-style): one epoch per epochFills internal fills ----
  val fillBits = log2Ceil(pp.epochFills + nBanks + 1)
  val useBits  = log2Ceil(pp.epochFills + 1) + 1
  val fillCnt  = RegInit(0.U(fillBits.W))
  val useCnt   = RegInit(0.U(useBits.W)) // saturating
  val fillNext = fillCnt +& PopCount(fiR.asUInt)
  val useWide  = useCnt +& usR.reduce(_ +& _)
  val useSat   = Mux(useWide >= (1 << useBits).U, ((1 << useBits) - 1).U, useWide)
  val useNext  = useSat(useBits - 1, 0)
  val epochEnd = fillNext >= pp.epochFills.U
  val degShl   = degree << 1
  val doubled  = Mux(degree === 0.U, 1.U(degBits.W),
                 Mux(degree >= (pp.degree / 2).U, pp.degree.U(degBits.W), degShl(degBits - 1, 0)))
  when (epochEnd) {
    fillCnt := 0.U
    useCnt  := 0.U
    when (useNext < pp.lowUses.U) { degree := degree >> 1 }
    .elsewhen (useNext >= pp.highUses.U) { degree := doubled }
  } .otherwise {
    fillCnt := fillNext(fillBits - 1, 0)
    useCnt  := useNext
  }

  // ---- at degree 0 the table still trains; after probeEvents training events the degree returns to 1 ----
  val probeBits = log2Ceil(pp.probeEvents + 1)
  val probeCnt  = RegInit(0.U(probeBits.W))
  when (degree =/= 0.U) {
    probeCnt := 0.U
  } .elsewhen (evV) {
    when (probeCnt === (pp.probeEvents - 1).U) {
      probeCnt := 0.U
      degree   := 1.U
      fillCnt  := 0.U
      useCnt   := 0.U
    } .otherwise {
      probeCnt := probeCnt + 1.U
    }
  }
}
