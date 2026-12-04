package sifive.blocks.inclusivecache

import chisel3._
import chisel3.util._
import freechips.rocketchip.util.DescribedSRAM

// L2HintDuelRRIP: the class of one access, for the RRPV update
class L2RripAccess(params: InclusiveCacheParameters) extends InclusiveCacheBundle(params)
{
  val way  = UInt(params.wayBits.W)
  val core = Bool() // an ordinary non-Hint A request other than an advertised L1D prefetch
  val l1pf = Bool() // an Acquire from the advertised L1D-prefetcher ids
}

class L2RripLookup(params: InclusiveCacheParameters, nMSHRs: Int) extends InclusiveCacheBundle(params)
{
  val mshr     = UInt(nMSHRs.W)
  val reload   = Bool()
  val ordinary = Bool() // an A request, excluding cache-control operations; includes Hints
  val hit      = Bool()
  val access   = new L2RripAccess(params)
}

class L2RripWrite(params: InclusiveCacheParameters) extends InclusiveCacheBundle(params)
{
  val way     = UInt(params.wayBits.W)
  val invalid = Bool()
  val newLine = Bool()
  val hint    = Bool()
}

object L2RripReplacer
{
  def maximum(xs: Seq[UInt]): UInt = {
    if (xs.size == 1) xs.head else {
      val (lo, hi) = xs.splitAt(xs.size / 2)
      val a = maximum(lo)
      val b = maximum(hi)
      Mux(a >= b, a, b)
    }
  }
  // The lowest-numbered way holding the row's maximum RRPV
  def firstMax(ages: Seq[UInt]): UInt = {
    val m = maximum(ages)
    PriorityEncoder(VecInit(ages.map(_ === m)).asUInt)
  }
}

/** L2HintDuelRRIP: 2-bit SRRIP ages (0 = re-used soon, 3 = evict first) plus a stored victim (the lowest-numbered way at
  * the set's maximum age) per set, in one 1R1W row RAM read alongside the directory. While an ABC MSHR works on a set
  * it owns the row (held, as PrefetchUseTracker does); the row is written back, with its new stored victim, the cycle
  * after the MSHR finishes. The victim for a fresh lookup is the RAM row's stored field, for a different-tag reload the
  * first maximum of the held row: both settle before the directory's tag compare, so the directory result path keeps
  * the parent's depth. Fills insert at 2, except prefetch-Hint fills: at 2 in 16 near-leader sets, at 3 in 16
  * far-leader sets, and in the other sets by the duel counter (misses of ordinary non-Hint lookups: +1 near, -1 far).
  */
class L2RripReplacer(params: InclusiveCacheParameters, nMSHRs: Int, rp: L2RripParams) extends Module
{
  val ways = params.cache.ways
  val io = IO(new Bundle {
    val read   = Flipped(Valid(UInt(params.setBits.W)))
    val lookup = Flipped(Valid(new L2RripLookup(params, nMSHRs)))
    val victim = Output(UInt(params.wayBits.W)) // with the directory result
    val sel    = Input(UInt(nMSHRs.W))
    val selSet = Input(UInt(params.setBits.W))
    val write  = Flipped(Valid(new L2RripWrite(params)))
    val repeat = Flipped(Valid(new L2RripAccess(params)))
    val finish = Input(Bool())
    val ready  = Output(Bool())
  })
  require (!rp.hintDuel || params.setBits >= 9, "L2HintDuelRRIP: the Hint duel needs >= 512 sets per bank")
  require (rp.pselBits >= 2)

  val agesBits = 2 * ways
  val rowBits  = agesBits + params.wayBits
  val agesType = Vec(ways, UInt(2.W))
  val rows = DescribedSRAM(name = "l2_rrip_rows", desc = "L2 SRRIP ages and stored victim",
    size = params.cache.sets, data = UInt(rowBits.W))
  val held = Reg(Vec(nMSHRs, agesType))

  // Reset wipe to ages 3 and victim 0. It starts with reset, a cycle before the directory's wipe of the same length,
  // so it is done before the first lookup (as PrefetchUseTracker's).
  val wipeCount = RegInit(0.U((params.setBits + 1).W))
  val wipeDone = wipeCount(params.setBits)
  when (!wipeDone) { wipeCount := wipeCount + 1.U }
  io.ready := wipeDone
  assert(wipeDone || !io.read.valid, "L2 SRRIP: read before the row RAM wipe")

  // Owner write-back, registered: the finishing MSHR's row (afterRepeat below) is written the next cycle with its
  // stored victim. A fresh read of that set only comes after the MSHR finished, so one pending write is enough; a
  // read in the write cycle takes the registered row (SRAM read/write collision behaviour is unspecified).
  val pendValid = RegNext(wipeDone && io.finish, false.B)
  val pendSet   = RegEnable(io.selSet, io.finish)
  val pendAges  = Reg(agesType)
  val pendRow   = Cat(L2RripReplacer.firstMax(pendAges.toSeq), pendAges.asUInt)
  val collision = io.read.valid && pendValid && io.read.bits === pendSet
  val ren1        = RegNext(io.read.valid, false.B)
  val bypassValid = RegNext(collision, false.B)
  val bypassRow   = RegEnable(pendRow, collision)
  val rawRow = rows.read(io.read.bits, io.read.valid)
  val ramRow = params.dirReg(Mux(bypassValid, bypassRow, rawRow), ren1)
  val ramAges   = ramRow(agesBits - 1, 0).asTypeOf(agesType)
  val ramVictim = ramRow(rowBits - 1, agesBits)

  val lk = io.lookup.bits
  val heldRow    = Mux1H(lk.mshr, held)
  val reloadRow  = lk.reload && lk.mshr.orR
  val currentRow = Mux(reloadRow, heldRow, ramAges)
  io.victim := Mux(reloadRow, L2RripReplacer.firstMax(heldRow.toSeq), ramVictim)

  // Lookup: an ordinary miss ages the row by (3 - max) (SRRIP's aging in one step; invalid ways sit at 3, so a set with
  // one does not age); a core hit goes to 0, an L1D-prefetch hit to min(age, 1); a Hint hit is not a use
  val lookupNext = WireInit(currentRow)
  val ageDelta = 3.U(2.W) - L2RripReplacer.maximum(currentRow.toSeq)
  when (io.lookup.valid && lk.ordinary) {
    when (!lk.hit) {
      for (w <- 0 until ways) { lookupNext(w) := currentRow(w) + ageDelta }
    } .elsewhen (lk.access.core) {
      lookupNext(lk.access.way) := 0.U
    } .elsewhen (lk.access.l1pf) {
      lookupNext(lk.access.way) := Mux(currentRow(lk.access.way) > 1.U, 1.U, currentRow(lk.access.way))
    }
  }

  // Hint-insertion duel: leader sets by the top four set bits r and the low bits o (o == {0,r}: near, o == {1,r}: far)
  def leader(set: UInt, far: Boolean): Bool = {
    val sb = params.setBits
    val r = set(sb - 1, sb - 4)
    val o = set(sb - 5, 0)
    o === Cat((if (far) 1 else 0).U(1.W), r)
  }
  val psel = RegInit((1 << (rp.pselBits - 1)).U(rp.pselBits.W))
  val selNear = leader(io.selSet, false)
  val selFar  = leader(io.selSet, true)
  val hintIns = if (!rp.hintDuel) 3.U(2.W) else
    Mux(selNear, 2.U(2.W), Mux(selFar, 3.U(2.W), Mux(psel(rp.pselBits - 1), 3.U(2.W), 2.U(2.W))))

  // Owner events: a directory write (an invalidation goes to 3, a new line to its insertion age; metadata-only writes
  // keep the age), then a same-tag queued request taking over the line (applied after the fill's insertion)
  val selectedRow = Mux1H(io.sel, held)
  val afterWrite = WireInit(selectedRow)
  when (io.write.valid) {
    when (io.write.bits.invalid) {
      afterWrite(io.write.bits.way) := 3.U
    } .elsewhen (io.write.bits.newLine) {
      afterWrite(io.write.bits.way) := Mux(io.write.bits.hint, hintIns, 2.U)
    }
  }
  val afterRepeat = WireInit(afterWrite)
  when (io.repeat.valid && !(io.write.valid && io.write.bits.invalid)) {
    when (io.repeat.bits.core) {
      afterRepeat(io.repeat.bits.way) := 0.U
    } .elsewhen (io.repeat.bits.l1pf) {
      afterRepeat(io.repeat.bits.way) := Mux(afterWrite(io.repeat.bits.way) > 1.U, 1.U, afterWrite(io.repeat.bits.way))
    }
  }

  for (i <- 0 until nMSHRs) {
    when (io.lookup.valid && lk.mshr(i)) { held(i) := lookupNext }
    when ((io.write.valid || io.repeat.valid) && io.sel(i)) { held(i) := afterRepeat }
  }
  // The held copy stays at finish: a different-tag reload consumes it at its next directory result
  when (io.finish) { pendAges := afterRepeat }
  when (!wipeDone || pendValid) {
    rows.write(Mux(wipeDone, pendSet, wipeCount(params.setBits - 1, 0)),
      Mux(wipeDone, pendRow, Cat(0.U(params.wayBits.W), Fill(agesBits, 1.U(1.W)))))
  }

  // Duel counter, a cycle after the result: misses of ordinary non-Hint lookups in the leader sets
  val lkSet   = params.dirReg(RegEnable(io.read.bits, io.read.valid), ren1)
  val duelUpd = RegNext(io.lookup.valid && lk.ordinary && !lk.hit && (lk.access.core || lk.access.l1pf), false.B)
  val duelNear = RegNext(leader(lkSet, false))
  val duelFar  = RegNext(leader(lkSet, true))
  val pselMax = ((1 << rp.pselBits) - 1).U
  when (duelUpd && duelNear && psel =/= pselMax) { psel := psel + 1.U }
  when (duelUpd && duelFar && psel =/= 0.U)      { psel := psel - 1.U }

  assert(!io.finish || io.sel.orR, "L2 SRRIP: ownerless row commit")
  assert(PopCount(io.sel) <= 1.U && (!io.lookup.valid || PopCount(lk.mshr) === 1.U), "L2 SRRIP: multiple row owners")
  assert(!((io.write.valid || io.repeat.valid || io.finish) && io.lookup.valid && (io.sel & lk.mshr).orR),
    "L2 SRRIP: directory result and scheduled update for one owner")
  assert(!(io.write.valid && io.repeat.valid) || io.write.bits.way === io.repeat.bits.way,
    "L2 SRRIP: write/repeat ways differ")
}
