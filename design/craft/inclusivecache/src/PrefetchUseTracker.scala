package sifive.blocks.inclusivecache

import chisel3._
import chisel3.util._
import freechips.rocketchip.diplomacy.IdRange
import freechips.rocketchip.util.DescribedSRAM

// Observational prefetch-use bookkeeping for the TMA counters.
//
// Per set, one row in a tracker RAM kept OUTSIDE the directory, so the
// cache's own state and timing are untouched; this only watches the scheduler.
//
//   unused(w) : way w holds a line a Hint brought that no demand has used yet
//     set   : a directory write installs a line a Hint brought (prefetch fill)
//     clear : a directory write invalidates the way or installs another line
//     clear : the first demand to reach the line (lookup hit, or a same-tag
//             reload onto the MSHR that holds it), which is counted as a use
//   ghost     : the tag of the last prefetched line evicted unused from the
//               set; a later core-demand miss on that tag is a prefetch that
//               had the right address but did not survive until use (too
//               early / self-evicted). One entry per set, so
//               evicted_then_demanded is a lower bound.
//
// Because a bit is cleared on first use, each prefetched line is credited at
// most once, however many times an L1 re-requests it (an L1I Get hit does not
// write the directory, so a directory flag could not be cleared by it).
//
// Every filled line ends in exactly one of: used_{acquire,get,l1pf,waited},
// evicted_unused, or still resident and unused when the counters are read.
//
// L2PageAhead: internal(w) marks an unused line an internal prefetch brought.
// It is only read where unused(w) is set, and unused(w) is only ever set by a
// new-line write, which also rewrites internal(w); so internal needs no clear
// on use (nothing new on the lookup / repeat use paths). The engine's inputs
// come from here, each registered where it is produced: training events (a
// core / L1D-prefetch / Get lookup miss, or the first use of an internal line,
// including a demand that waited on its fill), internal fills, and first uses.
//
// Access pattern. While an ABC MSHR works on a set it is the only thing that
// can change that set's row (other A requests to the set queue behind it; the
// BC/C MSHRs never move a line in or out of the set in the last-level cache).
// So the row is read alongside the directory read that allocates the MSHR,
// held in a per-MSHR register while the MSHR works (updated by its lookups,
// directory writes and same-tag reloads), and written back when it finishes.
// That is at most one RAM read (with each directory read) and one RAM write
// (the one scheduled MSHR) per cycle.

class PfUseRow(params: InclusiveCacheParameters) extends InclusiveCacheBundle(params)
{
  val ghostTag   = UInt(params.tagBits.W)
  val ghostValid = Bool()
  val unused     = UInt(params.cache.ways.W) // bit w = way w
  // L2PageAhead: bit w = way w's unused line was brought by an internal prefetch
  val internal   = if (params.micro.pageAhead.isDefined) Some(UInt(params.cache.ways.W)) else None
}

class PfUseAccess(params: InclusiveCacheParameters) extends InclusiveCacheBundle(params)
{
  val way     = UInt(params.wayBits.W)
  val tag     = UInt(params.tagBits.W)
  val hit     = Bool() // directory hit (lookups only)
  val acquire = Bool() // AcquireBlock/AcquirePerm from a core demand
  val write   = Bool() // an Acquire for write permission (NtoT/BtoT): a store miss or upgrade
  val get     = Bool() // Get (in practice the L1I)
  val l1pf    = Bool() // Acquire from an L1D-prefetcher source id
}

class PfUseLookup(params: InclusiveCacheParameters, nMSHRs: Int) extends InclusiveCacheBundle(params)
{
  val mshr   = UInt(nMSHRs.W) // one-hot: the MSHR the directory result goes to
  val reload = Bool()         // a different-tag reload in the MSHR's own set: keep its row
  val demand = Bool()         // a demand lookup, to be counted
  val access = new PfUseAccess(params)
}

class PfUseWrite(params: InclusiveCacheParameters) extends InclusiveCacheBundle(params)
{
  val way     = UInt(params.wayBits.W)
  val brought = Bool() // the write installs a line a Hint brought (a prefetch fill)
  val newLine = Bool() // way invalidated or refilled with a different line
  val oldTag  = UInt(params.tagBits.W) // tag in the way before this write
  val newTag  = UInt(params.tagBits.W) // tag being written
  val waited  = Bool() // a core demand for this line queued behind the writing (Hint) MSHR
  // L2PageAhead: the writing MSHR's request is an internal prefetch
  val internal = if (params.micro.pageAhead.isDefined) Some(Bool()) else None
}

// L2PageAhead: a training event for the page-ahead engine, a line of this bank
class PfUseTrain(params: InclusiveCacheParameters) extends InclusiveCacheBundle(params)
{
  val tag = UInt(params.tagBits.W)
  val set = UInt(params.setBits.W)
}

class PrefetchUseTracker(params: InclusiveCacheParameters, nMSHRs: Int) extends Module
{
  val io = IO(new Bundle {
    // Every directory read, in the cycle it is issued (Scheduler: directory.io.read)
    val read   = Flipped(Valid(UInt(params.setBits.W)))
    // Directory result for an ABC MSHR, aligned with directory.io.result
    val lookup = Flipped(Valid(new PfUseLookup(params, nMSHRs)))
    // The scheduled MSHR (one-hot over the ABC MSHRs) and its set; the three
    // events below all belong to it
    val sel    = Input(UInt(nMSHRs.W))
    val selSet = Input(UInt(params.setBits.W))
    // Directory write, at enqueue (Scheduler: directory.io.write.fire)
    val write  = Flipped(Valid(new PfUseWrite(params)))
    // Demand reloaded onto the MSHR with the same tag (no directory lookup)
    val repeat = Flipped(Valid(new PfUseAccess(params)))
    // The MSHR finishes its request (schedule.reload): write its row back
    val finish = Input(Bool())
    // Reset wipe of the RAM is complete
    val ready  = Output(Bool())

    // Per-cycle increments (lookup and repeat can both count in one cycle)
    val usedAcquire         = Output(UInt(2.W))
    val usedGet             = Output(UInt(2.W))
    val usedL1pf            = Output(UInt(2.W))
    val usedWaited          = Output(Bool())
    val evictUnused         = Output(Bool())
    val filled              = Output(Bool())
    // Core-demand lookups that miss (excl. the L1D prefetcher), by request type
    val demandMissReadData  = Output(Bool()) // an Acquire NtoB (L1D load)
    val demandMissReadInstr = Output(Bool()) // a Get (L1I fetch)
    val demandMissWrite     = Output(Bool()) // an Acquire NtoT/BtoT (a store miss)
    val l1pfMiss            = Output(Bool())
    val evictedThenDemanded = Output(Bool())
    // L2PageAhead (registered): one training event per cycle (a lookup's first), internal-prefetch fills, first uses
    // of internal lines (a lookup's and the scheduled MSHR's)
    val pfTrain  = if (params.micro.pageAhead.isDefined) Some(Output(Valid(new PfUseTrain(params)))) else None
    val pfFilled = if (params.micro.pageAhead.isDefined) Some(Output(Bool())) else None
    val pfUsed   = if (params.micro.pageAhead.isDefined) Some(Output(UInt(2.W))) else None
  })

  val rowBits = new PfUseRow(params).getWidth
  val rows = DescribedSRAM(
    name = "pf_use_rows",
    desc = "Prefetch-use tracker RAM",
    size = params.cache.sets,
    data = UInt(rowBits.W)
  )
  val held = Reg(Vec(nMSHRs, new PfUseRow(params)))

  // Wipe the RAM to 0s after reset. Starts no later than the Directory's own
  // wipe and has the same length, so it is done before the first lookup.
  val wipeCount = RegInit(0.U((params.setBits + 1).W))
  val wipeDone = wipeCount(params.setBits)
  when (!wipeDone) { wipeCount := wipeCount + 1.U }
  io.ready := wipeDone
  assert (wipeDone || !io.read.valid, "PrefetchUseTracker: directory read before the tracker RAM wipe finished")

  // ---- RAM read, aligned like the Directory's own read ----
  val ren  = io.read.valid
  val ren1 = RegNext(ren, false.B)
  val ramRow = params.dirReg(rows.read(io.read.bits, ren), ren1).asTypeOf(new PfUseRow(params))

  // ---- lookups: load (or keep) the MSHR's row, count a demand's use or miss ----
  val lk = io.lookup.bits
  val lkRow = Mux(lk.reload, Mux1H(lk.mshr, held), ramRow)
  val lkBit = lkRow.unused(lk.access.way)
  val lkDemand = io.lookup.valid && lk.demand
  val lkUse = lkDemand && lk.access.hit && lkBit
  val lkCoreMiss = lkDemand && !lk.access.hit && !lk.access.l1pf && (lk.access.acquire || lk.access.get)
  val lkGhost = lkCoreMiss && lkRow.ghostValid && lkRow.ghostTag === lk.access.tag

  val lkNext = WireInit(lkRow)
  when (lkUse)   { lkNext.unused := lkRow.unused & ~UIntToOH(lk.access.way, params.cache.ways) }
  when (lkGhost) { lkNext.ghostValid := false.B }

  // ---- directory write by the scheduled MSHR ----
  // A prefetch fill that a core demand is already queued behind is consumed by
  // that demand: count it as waited now and leave the bit clear, so however
  // the demand later reaches the line it is not counted again.
  val selRow = Mux1H(io.sel, held)
  val wr = io.write.bits
  val wrMask = UIntToOH(wr.way, params.cache.ways)
  val wrOld = selRow.unused(wr.way)
  val wrWaited = io.write.valid && wr.brought && wr.waited
  val wrNew = (wr.brought && !wr.waited) || (wrOld && !wr.newLine)
  val wrEvictUnused = io.write.valid && wr.newLine && wrOld

  val afterWrite = WireInit(selRow)
  when (io.write.valid) {
    afterWrite.unused := (selRow.unused & ~wrMask) | Mux(wrNew, wrMask, 0.U)
    // Re-prefetched before any demand asked for it: the old eviction no longer decides anything
    when (wr.brought && selRow.ghostValid && selRow.ghostTag === wr.newTag) { afterWrite.ghostValid := false.B }
    when (wrEvictUnused) {
      afterWrite.ghostValid := true.B
      afterWrite.ghostTag   := wr.oldTag
    }
  }
  // L2PageAhead: a new line's internal bit is its writer's (meaningful only with unused: brought && !waited)
  afterWrite.internal.foreach { ai =>
    val intOld = selRow.internal.get(wr.way)
    val intNew = (wr.brought && wr.internal.get) || (intOld && !wr.newLine)
    when (io.write.valid) { ai := (selRow.internal.get & ~wrMask) | Mux(intNew, wrMask, 0.U) }
  }

  // ---- same-tag reload ----
  // A repeat sees the line as this cycle's write leaves it. If that write is
  // the Hint's own fill, the demand was waiting on the prefetch. (Normally the
  // queue-time flag above already counted it; this catches a demand that was
  // bypassed straight onto the MSHR in its final cycle.)
  val rp = io.repeat.bits
  val rpUse  = io.repeat.valid && afterWrite.unused(rp.way)
  val rpLate = rpUse && io.write.valid && wr.brought && !rp.l1pf

  val afterRepeat = WireInit(afterWrite)
  when (rpUse) { afterRepeat.unused := afterWrite.unused & ~UIntToOH(rp.way, params.cache.ways) }

  assert (!(io.write.valid && io.repeat.valid) || wr.way === rp.way,
    "PrefetchUseTracker: repeat and write in one cycle must be the same MSHR's line")
  assert (!((io.write.valid || io.repeat.valid || io.finish) && io.lookup.valid && (io.sel & lk.mshr).orR),
    "PrefetchUseTracker: an MSHR cannot get a directory result and be scheduled in one cycle")

  // TimingL2FastPop (perf_opt 0): the scheduled MSHR's held row is updated from its own register, not from
  // selRow = Mux1H(io.sel, held): only that row is written, so the value is the same, and the late MSHR select
  // (request_set -> mshr_selectOH) now only enables the write instead of leading the ghost-tag compare and the
  // unused / internal updates of every row (held_N_ghostValid, -2120 ps in the implement version's DigitalTop)
  def applyWriteRepeat(row: PfUseRow): PfUseRow = {
    val aw     = WireInit(row)
    val old    = row.unused(wr.way)
    val newBit = (wr.brought && !wr.waited) || (old && !wr.newLine)
    when (io.write.valid) {
      aw.unused := (row.unused & ~wrMask) | Mux(newBit, wrMask, 0.U)
      when (wr.brought && row.ghostValid && row.ghostTag === wr.newTag) { aw.ghostValid := false.B }
      when (wr.newLine && old) {
        aw.ghostValid := true.B
        aw.ghostTag   := wr.oldTag
      }
    }
    aw.internal.foreach { ai =>
      val intNew = (wr.brought && wr.internal.get) || (row.internal.get(wr.way) && !wr.newLine)
      when (io.write.valid) { ai := (row.internal.get & ~wrMask) | Mux(intNew, wrMask, 0.U) }
    }
    val ar = WireInit(aw)
    when (io.repeat.valid && aw.unused(rp.way)) { ar.unused := aw.unused & ~UIntToOH(rp.way, params.cache.ways) }
    ar
  }

  // ---- state updates ----
  for (i <- 0 until nMSHRs) {
    when (io.lookup.valid && lk.mshr(i)) { held(i) := lkNext }
    when ((io.write.valid || io.repeat.valid) && io.sel(i)) {
      held(i) := (if (params.micro.requestFastPop) applyWriteRepeat(held(i)) else afterRepeat)
    }
  }
  // One write port: the reset wipe, then MSHR write-backs
  when (!wipeDone || io.finish) {
    rows.write(Mux(wipeDone, io.selSet, wipeCount(params.setBits - 1, 0)),
               Mux(wipeDone, afterRepeat.asUInt, 0.U))
  }

  // ---- counts ----
  def count(use: Bool, a: PfUseAccess, f: PfUseAccess => Bool): UInt = (use && f(a)).asUInt
  val rpOnTime = rpUse && !rpLate
  io.usedAcquire := count(lkUse, lk.access, a => a.acquire && !a.l1pf) +& count(rpOnTime, rp, a => a.acquire && !a.l1pf)
  io.usedGet     := count(lkUse, lk.access, _.get)                     +& count(rpOnTime, rp, _.get)
  io.usedL1pf    := count(lkUse, lk.access, _.l1pf)                    +& count(rpUse,    rp, _.l1pf)
  io.usedWaited  := wrWaited || rpLate
  io.evictUnused := wrEvictUnused
  io.filled      := io.write.valid && wr.brought
  io.demandMissReadData  := lkCoreMiss && lk.access.acquire && !lk.access.write
  io.demandMissReadInstr := lkCoreMiss && lk.access.get
  io.demandMissWrite     := lkCoreMiss && lk.access.write
  io.l1pfMiss    := lkDemand && !lk.access.hit && lk.access.l1pf
  io.evictedThenDemanded := lkGhost

  // ---- L2PageAhead: the engine's inputs, each registered here (nothing new behind the use / count cones) ----
  if (params.micro.pageAhead.isDefined) {
    // A lookup: a core / L1D-prefetch Acquire or Get miss (the demandMiss* / l1pfMiss lookups), or a first use of an
    // internal line; the line is the lookup's tag and its read's set (aligned with the result as the RAM row is)
    val lkUseInt = lkUse && lkRow.internal.get(lk.access.way)
    val lkTrain  = (lkDemand && !lk.access.hit && (lk.access.acquire || lk.access.get)) || lkUseInt
    val lkSet    = params.dirReg(RegNext(io.read.bits), ren1)
    // The scheduled MSHR: a same-tag reload's first use of an internal line, or the internal fill a core demand
    // waited on (counted as used_waited); the line is the MSHR's (its directory write's tag, selSet)
    val selUseInt = (rpUse && afterWrite.internal.get(rp.way)) || (wrWaited && wr.internal.get)
    val lkTrainR  = RegNext(lkTrain, false.B)
    val lkTagR    = RegNext(lk.access.tag)
    val lkSetR    = RegNext(lkSet)
    val selTrainR = RegNext(selUseInt, false.B)
    val selTagR   = RegNext(wr.newTag)
    val selSetR   = RegNext(io.selSet)
    io.pfTrain.get.valid    := lkTrainR || selTrainR // the lookup's event first; a same-cycle MSHR event is dropped
    io.pfTrain.get.bits.tag := Mux(lkTrainR, lkTagR, selTagR)
    io.pfTrain.get.bits.set := Mux(lkTrainR, lkSetR, selSetR)
    io.pfFilled.get := RegNext(io.write.valid && wr.brought && wr.internal.get, false.B)
    io.pfUsed.get   := RegNext(lkUseInt.asUInt +& selUseInt.asUInt, 0.U(2.W))
  }
}

object PrefetchUseTracker
{
  // An L1 client marks its prefetch-initiated source ids by appending
  // "{l1pf-ids:<lo>-<hi>}" to its TLMasterParameters name, with [lo, hi)
  // relative to the client's own sourceId.start. Source remapping on the way
  // here (xbars, TLPrefetcher) moves each client's range as a block, so the
  // offset survives and only the base needs to be re-read from this edge.
  private val Tag = """\{l1pf-ids:(\d+)-(\d+)\}""".r

  def l1pfSourceRanges(params: InclusiveCacheParameters): Seq[IdRange] =
    params.inner.client.clients.flatMap { c =>
      Tag.findFirstMatchIn(c.name).map { m =>
        val r = IdRange(c.sourceId.start + m.group(1).toInt, c.sourceId.start + m.group(2).toInt)
        require(r.start >= c.sourceId.start && r.end <= c.sourceId.end,
          s"l1pf-ids ${r} outside client '${c.name}' range ${c.sourceId}")
        r
      }
    }
}
