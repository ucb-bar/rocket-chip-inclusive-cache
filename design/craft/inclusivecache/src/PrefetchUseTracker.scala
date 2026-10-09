package sifive.blocks.inclusivecache

import chisel3._
import chisel3.util._
import freechips.rocketchip.diplomacy.IdRange

// Observational prefetch-use bookkeeping for the TMA counters.
//
// One "unused" bit per (set, way), kept OUTSIDE the directory so that clearing
// it on a demand hit never costs a directory write. The cache's own state and
// timing are untouched; this only watches the scheduler.
//
//   set   : a directory write installs a line a Hint brought (prefetch_brought)
//   clear : a directory write invalidates the slot or installs another line
//   clear : the first demand to reach the line (lookup hit, or a same-tag
//           reload onto the MSHR that holds it), which is counted as a use
//
// Because a bit is cleared on first use, each prefetched line is credited at
// most once, however many times an L1 re-requests it. (The directory's
// prefetch_brought flag is only cleared by a writeback, which a Get hit never
// performs, so counters built on it re-credit every L1I refetch.)
//
// Every filled line ends in exactly one of: used_{acquire,get,l1pf,waited},
// evicted_unused, or still resident and unused when the counters are read.
//
// A one-entry "ghost" per set remembers the tag of the last prefetched line
// evicted unused; a later demand miss on that tag is a prefetch that had the
// right address but did not survive until use (too early / self-evicted).
// One entry per set makes evicted_then_demanded a lower bound.

class PfUseAccess(params: InclusiveCacheParameters) extends InclusiveCacheBundle(params)
{
  val set     = UInt(params.setBits.W)
  val way     = UInt(params.wayBits.W)
  val tag     = UInt(params.tagBits.W)
  val hit     = Bool() // directory hit (lookups only)
  val hint    = Bool() // an allocating Hint's lookup (redundancy split); else a demand
  val l1held  = Bool() // the hit line is held by some inner client (Hint lookups only)
  val acquire = Bool() // AcquireBlock/AcquirePerm from a core demand
  val get     = Bool() // Get (in practice the L1I)
  val l1pf    = Bool() // Acquire from an L1D-prefetcher source id
}

class PfUseWrite(params: InclusiveCacheParameters) extends InclusiveCacheBundle(params)
{
  val set     = UInt(params.setBits.W)
  val way     = UInt(params.wayBits.W)
  val brought = Bool() // the written entry has prefetch_brought set (a prefetch fill)
  val newLine = Bool() // slot invalidated or refilled with a different line
  val oldTag  = UInt(params.tagBits.W) // tag in the slot before this write
  val newTag  = UInt(params.tagBits.W) // tag being written
  val waited  = Bool() // a core demand for this line queued behind the writing (Hint) MSHR
}

class PrefetchUseTracker(params: InclusiveCacheParameters) extends Module
{
  val io = IO(new Bundle {
    // Directory write, at enqueue (Scheduler: directory.io.write.fire)
    val write  = Flipped(Valid(new PfUseWrite(params)))
    // Directory lookup by a demand or an allocating Hint, aligned with directory.io.result
    val lookup = Flipped(Valid(new PfUseAccess(params)))
    // Demand reloaded onto its MSHR with the same tag (no directory lookup).
    // Same MSHR as any same-cycle write, so same set/way.
    val repeat = Flipped(Valid(new PfUseAccess(params)))

    // Per-cycle increments (lookup and repeat can both count in one cycle)
    val usedAcquire         = Output(UInt(2.W))
    val usedGet             = Output(UInt(2.W))
    val usedL1pf            = Output(UInt(2.W))
    val usedWaited          = Output(Bool())
    val evictUnused         = Output(Bool())
    val filled              = Output(Bool())
    val demandMiss          = Output(Bool())
    val l1pfMiss            = Output(Bool())
    val evictedThenDemanded = Output(Bool())
    val redundantDup        = Output(Bool())
    val redundantL1held     = Output(Bool())
  })

  val unused = RegInit(VecInit.fill(params.cache.sets, params.cache.ways)(false.B))
  val ghostValid = RegInit(VecInit.fill(params.cache.sets)(false.B))
  val ghostTag = Reg(Vec(params.cache.sets, UInt(params.tagBits.W)))

  // ---- directory write ----
  // A prefetch fill that a core demand is already queued behind is consumed by
  // that demand: count it as waited now and leave the bit clear, so however
  // the demand later reaches the line it is not counted again.
  val wr = io.write.bits
  val wrOld = unused(wr.set)(wr.way)
  val wrWaited = io.write.valid && wr.brought && wr.waited
  val wrNew = (wr.brought && !wr.waited) || (wrOld && !wr.newLine)

  // ---- same-tag reload ----
  // A repeat sees the line as this cycle's write leaves it. If that write is
  // the Hint's own fill, the demand was waiting on the prefetch. (Normally the
  // queue-time flag above already counted it; this catches a demand that was
  // bypassed straight onto the MSHR in its final cycle.)
  val rp = io.repeat.bits
  val rpCur  = Mux(io.write.valid, wrNew, unused(rp.set)(rp.way))
  val rpUse  = io.repeat.valid && rpCur
  val rpLate = rpUse && io.write.valid && wr.brought && !rp.l1pf

  // ---- lookups ----
  val lk = io.lookup.bits
  val lkBit = unused(lk.set)(lk.way)
  val lkDemand = io.lookup.valid && !lk.hint
  val lkUse = lkDemand && lk.hit && lkBit
  val lkCoreMiss = lkDemand && !lk.hit && !lk.l1pf && (lk.acquire || lk.get)
  val lkGhost = lkCoreMiss && ghostValid(lk.set) && ghostTag(lk.set) === lk.tag
  val lkHintHit = io.lookup.valid && lk.hint && lk.hit

  // ---- state updates (connect order sets priority) ----
  when (lkUse)          { unused(lk.set)(lk.way) := false.B }
  when (io.write.valid) { unused(wr.set)(wr.way) := wrNew }
  when (rpUse)          { unused(rp.set)(rp.way) := false.B }

  when (lkGhost) { ghostValid(lk.set) := false.B }
  // Re-prefetched before any demand asked for it: the old eviction no longer decides anything
  when (io.write.valid && wr.brought && ghostValid(wr.set) && ghostTag(wr.set) === wr.newTag) {
    ghostValid(wr.set) := false.B
  }
  when (io.evictUnused) {
    ghostValid(wr.set) := true.B
    ghostTag(wr.set)   := wr.oldTag
  }

  assert (!(io.write.valid && io.repeat.valid) || (wr.set === rp.set && wr.way === rp.way),
    "PrefetchUseTracker: repeat and write in one cycle must be the same MSHR's line")

  // ---- counts ----
  def count(use: Bool, a: PfUseAccess, f: PfUseAccess => Bool): UInt = (use && f(a)).asUInt
  val rpOnTime = rpUse && !rpLate
  io.usedAcquire := count(lkUse, lk, a => a.acquire && !a.l1pf) +& count(rpOnTime, rp, a => a.acquire && !a.l1pf)
  io.usedGet     := count(lkUse, lk, _.get)                     +& count(rpOnTime, rp, _.get)
  io.usedL1pf    := count(lkUse, lk, _.l1pf)                    +& count(rpUse,    rp, _.l1pf)
  io.usedWaited  := wrWaited || rpLate
  io.evictUnused := io.write.valid && wr.newLine && wrOld
  io.filled      := io.write.valid && wr.brought
  io.demandMiss  := lkCoreMiss
  io.l1pfMiss    := lkDemand && !lk.hit && lk.l1pf
  io.evictedThenDemanded := lkGhost
  // A redundant Hint found the line resident because: an earlier prefetch of
  // ours brought it and nobody has used it yet (duplicate), or an L1 holds it
  // (prefetching behind the access stream). The rest is derived:
  // other = l2_pf_hint_alloc_dir_hit - dup - l1held.
  io.redundantDup    := lkHintHit && lkBit
  io.redundantL1held := lkHintHit && !lkBit && lk.l1held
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
