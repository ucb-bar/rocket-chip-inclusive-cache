/*
 * Copyright 2019 SiFive, Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You should have received a copy of LICENSE.Apache2 along with
 * this software. If not, you may obtain a copy at
 *
 *    https://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

package sifive.blocks.inclusivecache

import chisel3._
import chisel3.util._
import freechips.rocketchip.diplomacy.AddressSet
import freechips.rocketchip.tilelink._
import freechips.rocketchip.tilelink.TLMessages._
import freechips.rocketchip.util._
import chisel3.experimental.dataview._
import midas.targetutils.PerfCounter

class InclusiveCacheBankScheduler(params: InclusiveCacheParameters) extends Module
{
  val io = IO(new Bundle {
    val in = Flipped(TLBundle(params.inner.bundle))
    val out = TLBundle(params.outer.bundle)
    // Way permissions
    val ways = Flipped(Vec(params.allClients, UInt(params.cache.ways.W)))
    val divs = Flipped(Vec(params.allClients, UInt((InclusiveCacheParameters.lfsrBits + 1).W)))
    // Control port
    val req = Flipped(Decoupled(new SinkXRequest(params)))
    val resp = Decoupled(new SourceXRequest(params))
    // L2 performance counter output for TMA integration
    val l2Counters = Output(Vec(InclusiveCacheParameters.L2_NUM_COUNTERS, UInt(64.W)))
    // L2PageAhead (with micro.pageAhead only): internal prefetch line addresses from the shared engine (into SinkX's
    // prefetch queue); registered outputs to it: a training event (tag / set of a core, L1D-prefetch or Get lookup
    // miss, or of a first use of an internally prefetched line), internal-prefetch fills, first uses of their lines
    val pfReq   = if (params.micro.pageAhead.isDefined) Some(Flipped(Decoupled(UInt(params.inner.bundle.addressBits.W)))) else None
    val pfTrain = if (params.micro.pageAhead.isDefined) Some(Output(Valid(new PfUseTrain(params)))) else None
    val pfFills = if (params.micro.pageAhead.isDefined) Some(Output(Bool())) else None
    val pfUses  = if (params.micro.pageAhead.isDefined) Some(Output(UInt(2.W))) else None
  })

  val sourceA = Module(new SourceA(params))
  val sourceB = Module(new SourceB(params))
  val sourceC = Module(new SourceC(params))
  val sourceD = Module(new SourceD(params))
  val sourceE = Module(new SourceE(params))
  val sourceX = Module(new SourceX(params))

  io.out.a <> sourceA.io.a
  io.out.c <> sourceC.io.c
  io.out.e <> sourceE.io.e
  io.in.b <> sourceB.io.b
  if (!params.micro.fillForward) { io.in.d <> sourceD.io.d } // FillForward: arbitrated with SinkD's forward below
  io.resp <> sourceX.io.x

  val sinkA = Module(new SinkA(params))
  val sinkC = Module(new SinkC(params))
  val sinkD = Module(new SinkD(params))
  val sinkE = Module(new SinkE(params))
  val sinkX = Module(new SinkX(params))

  sinkA.io.a <> io.in.a
  sinkC.io.c <> io.in.c
  sinkE.io.e <> io.in.e
  sinkD.io.d <> io.out.d
  // L2ResponseBypass (FillForward): SinkD's forwarded refill beats go out ahead of SourceD (message-locked arbiter)
  if (params.micro.fillForward) TLArbiter.lowest(params.inner, io.in.d, sinkD.io.fwd, sourceD.io.d)
  else sinkD.io.fwd.ready := false.B
  sinkX.io.x <> io.req

  io.out.b.ready := true.B // disconnected

  // Prefetch/demand performance counters (naming convention: domain_action_condition)
  // NOTE: allocation-scoped counters only increment when a request ALLOCATES a fresh MSHR
  // (requests that queue behind an existing same-set MSHR are not counted there).
  val ctr_pf_hint_req_accepted       = RegInit(0.U(64.W))
  val ctr_pf_filled                          = RegInit(0.U(64.W))
  val ctr_misses                             = RegInit(0.U(64.W)) // every A-channel lookup that misses
  val ctr_total_accesses                     = RegInit(0.U(64.W)) // every A-channel request accepted
  // Eviction, MSHR utilization, stalls
  val ctr_evictions_dirty                    = RegInit(0.U(64.W))
  val ctr_evictions_clean                    = RegInit(0.U(64.W))
  val ctr_pf_evicted_then_demanded           = RegInit(0.U(64.W))
  val ctr_mshr_occupancy_sum                 = RegInit(0.U(64.W))
  val ctr_mshr_full_cycles                   = RegInit(0.U(64.W))
  val ctr_set_conflict_stall_cycles          = RegInit(0.U(64.W))
  val ctr_bank_conflict_cycles               = RegInit(0.U(64.W))
  val ctr_demand_miss_pending                = RegInit(0.U(64.W))
  // Prefetch-use counters from PrefetchUseTracker: each prefetched line is credited at most once
  val ctr_pf_used_acquire                    = RegInit(0.U(64.W))
  val ctr_pf_used_get                        = RegInit(0.U(64.W))
  val ctr_pf_used_l1pf                       = RegInit(0.U(64.W))
  val ctr_pf_used_waited                     = RegInit(0.U(64.W))
  val ctr_pf_evicted_unused                  = RegInit(0.U(64.W))
  val ctr_l1pf_miss                          = RegInit(0.U(64.W))
  // Core-demand misses by request type, and store upgrades (BtoT)
  val ctr_demand_miss_read_data              = RegInit(0.U(64.W))
  val ctr_demand_miss_read_instruct          = RegInit(0.U(64.W))
  val ctr_demand_miss_write                  = RegInit(0.U(64.W))
  val ctr_demand_miss_upgrade                = RegInit(0.U(64.W))

  // Prefetch Hint requests accepted by SinkA (L2)
  when (sinkA.io.req.fire && sinkA.io.req.bits.opcode === Hint) {
    ctr_pf_hint_req_accepted := ctr_pf_hint_req_accepted + 1.U
  }

  val directory = Module(new Directory(params))
  val bankedStore = Module(new BankedStore(params))
  val requestsParams = ListBufferParameters(new QueuedRequest(params), 3*params.mshrs, params.secondary, false,
    headCache = params.micro.requestHeadCache, fastPop = params.micro.requestFastPop)
  val requests = Module(if (params.micro.requestFastPop) new ListBufferFastPop(requestsParams) else new ListBuffer(requestsParams))
  // TimingL2FastPop: no new request bypasses the request queues into its reloading MSHR (it waits a cycle instead),
  // and each MSHR's refill is preselected from the queue heads (below)
  val fastPop = params.micro.requestFastPop
  val mshrs = Seq.fill(params.mshrs) { Module(new MSHR(params)) }
  val abc_mshrs = mshrs.init.init
  val bc_mshr = mshrs.init.last
  val c_mshr = mshrs.last
  val nestedwb = Wire(new NestedWriteback(params))

  // L2EarlyAcquire8 reservations precede the Acquire and last until all parked beats drain.
  // Availability uses the old busy vector, so a released slot cannot be reclaimed this cycle.
  if (params.holdSlots > 0) {
    val hold_busy = RegInit(VecInit(Seq.fill(params.holdSlots)(false.B)))
    val hold_owner = Reg(Vec(params.holdSlots, UInt(log2Ceil(params.mshrs).W)))
    val hold_needed = VecInit(mshrs.map(_.io.status.bits.hold_needed))
    val hold_claims = VecInit(mshrs.map(_.io.hold_claim)).asUInt
    val free_slot = PriorityEncoder(~hold_busy.asUInt)
    val have_slot = !hold_busy.asUInt.andR
    assert(PopCount(hold_claims) <= 1.U, "At most one directory result can claim a Grant hold")

    mshrs.foreach { m =>
      m.io.hold_avail := have_slot
      m.io.hold_free_slot := free_slot
      when (m.io.hold_claim) {
        assert(m.io.directory.valid && have_slot, "Grant hold must be reserved on a fresh directory result")
      }
    }
    sinkD.io.hold_needed := hold_needed(sinkD.io.source)
    sinkD.io.hold_slot := VecInit(mshrs.map(_.io.status.bits.hold_slot))(sinkD.io.source)
    for (i <- 0 until params.holdSlots) {
      sinkD.io.hold_reserved(i) := hold_busy(i)
      sinkD.io.hold_owner(i) := hold_owner(i)
      sinkD.io.slot_hold_needed(i) := hold_busy(i) && hold_needed(hold_owner(i))
      when (hold_busy(i) && !hold_needed(hold_owner(i)) && !sinkD.io.hold_busy(i)) {
        hold_busy(i) := false.B
      }
    }
    when (hold_claims.orR) {
      assert(have_slot)
      hold_busy(free_slot) := true.B
      hold_owner(free_slot) := OHToUInt(hold_claims)
    }
  } else {
    mshrs.foreach { m =>
      m.io.hold_avail := false.B
      m.io.hold_free_slot := 0.U
    }
    sinkD.io.hold_needed := false.B
    sinkD.io.hold_slot := 0.U
  }

  // Deliver messages from Sinks to MSHRs
  mshrs.zipWithIndex.foreach { case (m, i) =>
    m.io.sinkc.valid := sinkC.io.resp.valid && sinkC.io.resp.bits.set === m.io.status.bits.set
    m.io.sinkd.valid := sinkD.io.resp.valid && sinkD.io.resp.bits.source === i.U
    m.io.sinke.valid := sinkE.io.resp.valid && sinkE.io.resp.bits.sink   === i.U
    m.io.sinkc.bits := sinkC.io.resp.bits
    m.io.sinkd.bits := sinkD.io.resp.bits
    m.io.sinke.bits := sinkE.io.resp.bits
    m.io.nestedwb := nestedwb
    m.io.release_data_buffered := sourceC.io.release_data_buffered.valid &&
      sourceC.io.release_data_buffered.bits === i.U
  }

  // If the pre-emption BC or C MSHR have a matching set, the normal MSHR must be blocked
  val mshr_stall_abc = abc_mshrs.map { m =>
    (bc_mshr.io.status.valid && m.io.status.bits.set === bc_mshr.io.status.bits.set) ||
    ( c_mshr.io.status.valid && m.io.status.bits.set ===  c_mshr.io.status.bits.set)
  }
  val mshr_stall_bc =
    c_mshr.io.status.valid && bc_mshr.io.status.bits.set === c_mshr.io.status.bits.set
  val mshr_stall_c = false.B
  val mshr_stall = mshr_stall_abc :+ mshr_stall_bc :+ mshr_stall_c


  val stall_abc = (mshr_stall_abc zip abc_mshrs) map { case (s, m) => s && m.io.status.valid }
  if (!params.lastLevel || !params.firstLevel)
    params.ccover(stall_abc.reduce(_||_), "SCHEDULER_ABC_INTERLOCK", "ABC MSHR interlocked due to pre-emption")
  if (!params.lastLevel)
    params.ccover(mshr_stall_bc && bc_mshr.io.status.valid, "SCHEDULER_BC_INTERLOCK", "BC MSHR interlocked due to pre-emption")

  // Consider scheduling an MSHR only if all the resources it requires are available
  val mshr_request = Cat((mshrs zip mshr_stall).map { case (m, s) =>
    m.io.schedule.valid && !s &&
      (sourceA.io.req.ready || !m.io.schedule.bits.a.valid) &&
      (sourceB.io.req.ready || !m.io.schedule.bits.b.valid) &&
      (sourceC.io.req.ready || !m.io.schedule.bits.c.valid) &&
      (sourceD.io.req.ready || !m.io.schedule.bits.d.valid) &&
      (sourceE.io.req.ready || !m.io.schedule.bits.e.valid) &&
      (sourceX.io.req.ready || !m.io.schedule.bits.x.valid) &&
      (directory.io.write.ready || !m.io.schedule.bits.dir.valid)
  }.reverse)

  // Round-robin arbitration of MSHRs
  val robin_filter = RegInit(0.U(params.mshrs.W))
  val robin_request = Cat(mshr_request, mshr_request & robin_filter)
  val mshr_selectOH2 = ~(leftOR(robin_request) << 1) & robin_request
  val mshr_selectOH = mshr_selectOH2(2*params.mshrs-1, params.mshrs) | mshr_selectOH2(params.mshrs-1, 0)
  val mshr_select = OHToUInt(mshr_selectOH)
  val schedule = Mux1H(mshr_selectOH, mshrs.map(_.io.schedule.bits))
  val scheduleTag = Mux1H(mshr_selectOH, mshrs.map(_.io.status.bits.tag))
  val scheduleSet = Mux1H(mshr_selectOH, mshrs.map(_.io.status.bits.set))

  // When an MSHR wins the schedule, it has lowest priority next time
  when (mshr_request.orR) { robin_filter := ~rightOR(mshr_selectOH) }

  // TimingL2SelCopy (schedSelCopy): the same round-robin grant from separate SchedulerGrant instances for the MSHRs'
  // schedule-ready strobes, their allocation strobes and the SourceD request. Hierarchy is kept, so synthesis cannot
  // merge them back into the one select whose fanout (every consumer below, ~300 loads per bit) it buffered as a long
  // chain in front of the MSHR state registers (request_set -> stall compare -> select -> ~30 buffers -> s_retire).
  // Every other consumer keeps mshr_selectOH.
  val selCopy = params.micro.schedSelCopy
  def grantCopy(name: String): UInt = if (!selCopy) mshr_selectOH else {
    val g = Module(new SchedulerGrant(params.mshrs))
    g.suggestName(name)
    g.io.request := mshr_request
    g.io.filter  := robin_filter
    g.io.grant
  }
  val selRdy   = grantCopy("selRdy_g")
  val selAlloc = grantCopy("selAlloc_g")
  val selD     = grantCopy("selD_g")
  if (selCopy) {
    assert(selRdy === mshr_selectOH && selAlloc === mshr_selectOH && selD === mshr_selectOH,
      "TimingL2SelCopy: a grant copy differs from mshr_selectOH")
  }
  // The SourceD request, from its own grant copy (schedule.d itself without TimingL2SelCopy)
  val scheduleD = if (selCopy) Mux1H(selD, mshrs.map(_.io.schedule.bits.d)) else schedule.d

  // Fill in which MSHR sends the request
  schedule.a.bits.source := mshr_select
  schedule.c.bits.source := Mux(schedule.c.bits.opcode(1), mshr_select, 0.U) // only set for Release[Data] not ProbeAck[Data]
  schedule.d.bits.sink   := mshr_select
  if (selCopy) { scheduleD.bits.sink := OHToUInt(selD) }

  sourceA.io.req.valid := schedule.a.valid
  sourceB.io.req.valid := schedule.b.valid
  sourceC.io.req.valid := schedule.c.valid
  sourceD.io.req.valid := scheduleD.valid
  sourceE.io.req.valid := schedule.e.valid
  sourceX.io.req.valid := schedule.x.valid

  sourceA.io.req.bits.viewAsSupertype(chiselTypeOf(schedule.a.bits)) := schedule.a.bits
  sourceB.io.req.bits.viewAsSupertype(chiselTypeOf(schedule.b.bits)) := schedule.b.bits
  sourceC.io.req.bits.viewAsSupertype(chiselTypeOf(schedule.c.bits)) := schedule.c.bits
  sourceD.io.req.bits.viewAsSupertype(chiselTypeOf(scheduleD.bits)) := scheduleD.bits
  sourceE.io.req.bits.viewAsSupertype(chiselTypeOf(schedule.e.bits)) := schedule.e.bits
  sourceX.io.req.bits.viewAsSupertype(chiselTypeOf(schedule.x.bits)) := schedule.x.bits

  directory.io.write.valid := schedule.dir.valid
  directory.io.write.bits.viewAsSupertype(chiselTypeOf(schedule.dir.bits)) := schedule.dir.bits

  // Forward meta-data changes from nested transaction completion
  val select_c  = mshr_selectOH(params.mshrs-1)
  val select_bc = mshr_selectOH(params.mshrs-2)
  nestedwb.set   := Mux(select_c, c_mshr.io.status.bits.set, bc_mshr.io.status.bits.set)
  nestedwb.tag   := Mux(select_c, c_mshr.io.status.bits.tag, bc_mshr.io.status.bits.tag)
  nestedwb.b_toN       := select_bc && bc_mshr.io.schedule.bits.dir.valid && bc_mshr.io.schedule.bits.dir.bits.data.state === MetaData.INVALID
  nestedwb.b_toB       := select_bc && bc_mshr.io.schedule.bits.dir.valid && bc_mshr.io.schedule.bits.dir.bits.data.state === MetaData.BRANCH
  nestedwb.b_clr_dirty := select_bc && bc_mshr.io.schedule.bits.dir.valid
  nestedwb.c_set_dirty := select_c  &&  c_mshr.io.schedule.bits.dir.valid && c_mshr.io.schedule.bits.dir.bits.data.dirty

  // Pick highest priority request
  val request = Wire(Decoupled(new FullRequest(params)))
  request.valid := directory.io.ready && (sinkA.io.req.valid || sinkX.io.req.valid || sinkC.io.req.valid)
  request.bits := Mux(sinkC.io.req.valid, sinkC.io.req.bits,
                  Mux(sinkX.io.req.valid, sinkX.io.req.bits, sinkA.io.req.bits))
  sinkC.io.req.ready := directory.io.ready && request.ready
  sinkX.io.req.ready := directory.io.ready && request.ready && !sinkC.io.req.valid
  sinkA.io.req.ready := directory.io.ready && request.ready && !sinkC.io.req.valid && !sinkX.io.req.valid

  // If no MSHR has been assigned to this set, we need to allocate one
  val setMatches = Cat(mshrs.map { m => m.io.status.valid && m.io.status.bits.set === request.bits.set }.reverse)
  val alloc = !setMatches.orR // NOTE: no matches also means no BC or C pre-emption on this set
  // If a same-set MSHR says that requests of this type must be blocked (for bounded time), do it
  val blockB = Mux1H(setMatches, mshrs.map(_.io.status.bits.blockB)) && request.bits.prio(1)
  val blockC = Mux1H(setMatches, mshrs.map(_.io.status.bits.blockC)) && request.bits.prio(2)
  // If a same-set MSHR says that requests of this type must be handled out-of-band, use special BC|C MSHR
  // ... these special MSHRs interlock the MSHR that said it should be pre-empted.
  val nestB  = Mux1H(setMatches, mshrs.map(_.io.status.bits.nestB))  && request.bits.prio(1)
  val nestC  = Mux1H(setMatches, mshrs.map(_.io.status.bits.nestC))  && request.bits.prio(2)
  // Prevent priority inversion; we may not queue to MSHRs beyond our level
  val prioFilter = Cat(request.bits.prio(2), !request.bits.prio(0), ~0.U((params.mshrs-2).W))
  val lowerMatches = setMatches & prioFilter
  // If we match an MSHR <= our priority that neither blocks nor nests us, queue to it.
  val queue = lowerMatches.orR && !nestB && !nestC && !blockB && !blockC

  if (!params.lastLevel) {
    params.ccover(request.valid && blockB, "SCHEDULER_BLOCKB", "Interlock B request while resolving set conflict")
    params.ccover(request.valid && nestB,  "SCHEDULER_NESTB", "Priority escalation from channel B")
  }
  if (!params.firstLevel) {
    params.ccover(request.valid && blockC, "SCHEDULER_BLOCKC", "Interlock C request while resolving set conflict")
    params.ccover(request.valid && nestC,  "SCHEDULER_NESTC", "Priority escalation from channel C")
  }
  params.ccover(request.valid && queue, "SCHEDULER_SECONDARY", "Enqueue secondary miss")

  // It might happen that lowerMatches has >1 bit if the two special MSHRs are in-use
  // We want to Q to the highest matching priority MSHR.
  val lowerMatches1 =
    Mux(lowerMatches(params.mshrs-1), 1.U << (params.mshrs-1),
    Mux(lowerMatches(params.mshrs-2), 1.U << (params.mshrs-2),
    lowerMatches))

  // Prefetch-use tracker (PrefetchUseTracker.scala). Observational only: it reads
  // scheduler/directory signals and drives nothing but the counters below. It
  // keeps one row per set for the ABC MSHRs (the BC/C MSHRs never move a line
  // in or out of a set in the last-level cache).
  val nAbc = params.mshrs - 2
  val pfUse = Module(new PrefetchUseTracker(params, nAbc))
  val l1pfRanges = PrefetchUseTracker.l1pfSourceRanges(params)
  println(s"InclusiveCache: L1 prefetch source ids ${if (l1pfRanges.isEmpty) "none" else l1pfRanges.mkString(", ")}")

  def pfUseIsDemand(r: QueuedRequest): Bool =
    r.prio(0) && r.opcode =/= Hint && !r.control.flush && !r.control.invalidate
  def pfUseIsL1pf(r: QueuedRequest): Bool =
    (r.opcode === AcquireBlock || r.opcode === AcquirePerm) &&
      l1pfRanges.map(_.contains(r.source)).foldLeft(false.B)(_ || _)
  def pfUseIsCoreDemand(r: QueuedRequest): Bool =
    pfUseIsDemand(r) && (r.opcode === AcquireBlock || r.opcode === AcquirePerm || r.opcode === Get) && !pfUseIsL1pf(r)
  def pfUseAccess(r: QueuedRequest, way: UInt): PfUseAccess = {
    val a = Wire(new PfUseAccess(params))
    val isAcquire = r.opcode === AcquireBlock || r.opcode === AcquirePerm
    a.way     := way
    a.tag     := r.tag
    a.hit     := false.B
    a.acquire := isAcquire
    a.write   := isAcquire && r.param =/= TLPermissions.NtoB
    a.get     := r.opcode === Get
    a.l1pf    := pfUseIsL1pf(r)
    a
  }

  // Late prefetch: a demand queues behind the in-flight prefetch MSHR of its
  // own line. Feeds the tracker's waited flag (l2_pf_used_waited) below.
  val matched_mshr_is_hint = Mux1H(lowerMatches1, mshrs.map(_.io.status.bits.is_hint))
  val matched_mshr_tag     = Mux1H(lowerMatches1, mshrs.map(_.io.status.bits.tag))
  val queued_behind_pf = request.valid && request.ready && queue && request.bits.prio(0) &&
                         request.bits.opcode =/= Hint && matched_mshr_is_hint
  val queued_same_line = matched_mshr_tag === request.bits.tag

  // Per MSHR: a core demand for the same line is queued behind this Hint. Read
  // by the tracker when the Hint's fill is written, so the line's first use is
  // counted as waited however the demand later reaches it. Cleared when the
  // MSHR finishes (its last schedule carries reload). A demand queued in that
  // final cycle is not flagged (it would leak into the MSHR's next request);
  // the tracker's same-cycle reload check covers it instead.
  val pf_waited = RegInit(VecInit(Seq.fill(params.mshrs)(false.B)))
  val queued_core_demand_same_line = queued_behind_pf && queued_same_line &&
    pfUseIsCoreDemand(WireInit(new QueuedRequest(params), init = request.bits))
  mshrs.zipWithIndex.foreach { case (m, i) =>
    val finishing = selRdy(i) && m.io.schedule.bits.reload
    when (finishing) { pf_waited(i) := false.B }
    .elsewhen (queued_core_demand_same_line && lowerMatches1(i)) { pf_waited(i) := true.B }
  }

  // Determine which of the queued requests to pop (supposing will_pop)
  val prio_requests = ~(~requests.io.valid | (requests.io.valid >> params.mshrs) | (requests.io.valid >> 2*params.mshrs))

  // TimingL2FastPop: each MSHR's refill -- the head of its highest-priority non-empty queue -- and that refill's tag
  // compare, from the ListBuffer's head and valid registers only (ahead of, and independent of, the MSHR arbiter).
  // lb_data is requests.io.data (the head of the popped queue) as a one-hot select of the scheduled MSHR's refill.
  val lb_refill = if (!fastPop) None else Some(VecInit((0 until params.mshrs).map { i =>
    Mux1H(Seq.tabulate(3)(k => prio_requests(k * params.mshrs + i)), Seq.tabulate(3)(k => requests.io.heads.get(k * params.mshrs + i)))
  }))
  val lb_refill_tag_mismatch = lb_refill.map(r => VecInit((r zip mshrs).map { case (d, m) => d.tag =/= m.io.status.bits.tag }).asUInt)
  val lb_data = lb_refill.map(r => Mux1H(mshr_selectOH, r)).getOrElse(requests.io.data)

  // If this goes to the scheduled MSHR, it may need to be bypassed
  // Alternatively, the MSHR may be refilled from a request queued in the ListBuffer
  val selected_requests = Cat(mshr_selectOH, mshr_selectOH, mshr_selectOH) & requests.io.valid
  val a_pop = selected_requests((0 + 1) * params.mshrs - 1, 0 * params.mshrs).orR
  val b_pop = selected_requests((1 + 1) * params.mshrs - 1, 1 * params.mshrs).orR
  val c_pop = selected_requests((2 + 1) * params.mshrs - 1, 2 * params.mshrs).orR
  val bypassMatches = (mshr_selectOH & lowerMatches1).orR &&
                      Mux(c_pop || request.bits.prio(2), !c_pop, Mux(b_pop || request.bits.prio(1), !b_pop, !a_pop))
  val may_pop = a_pop || b_pop || c_pop
  val bypass = if (fastPop) false.B else request.valid && queue && bypassMatches
  val will_reload = schedule.reload && (may_pop || bypass)
  val will_pop = schedule.reload && may_pop && !bypass

  params.ccover(mshr_selectOH.orR && bypass, "SCHEDULER_BYPASS", "Bypass new request directly to conflicting MSHR")
  params.ccover(mshr_selectOH.orR && will_reload, "SCHEDULER_RELOAD", "Back-to-back service of two requests")
  params.ccover(mshr_selectOH.orR && will_pop, "SCHEDULER_POP", "Service of a secondary miss")

  // Repeat the above logic, but without the fan-in
  mshrs.zipWithIndex.foreach { case (m, i) =>
    val sel = selAlloc(i) // TimingL2SelCopy: the allocation strobes' grant copy
    m.io.schedule.ready := selRdy(i)
    val a_pop = requests.io.valid(params.mshrs * 0 + i)
    val b_pop = requests.io.valid(params.mshrs * 1 + i)
    val c_pop = requests.io.valid(params.mshrs * 2 + i)
    val bypassMatches = lowerMatches1(i) &&
                        Mux(c_pop || request.bits.prio(2), !c_pop, Mux(b_pop || request.bits.prio(1), !b_pop, !a_pop))
    val may_pop = a_pop || b_pop || c_pop
    val bypass = if (fastPop) false.B else request.valid && queue && bypassMatches
    val will_reload = m.io.schedule.bits.reload && (may_pop || bypass)
    if (fastPop) {
      // A valid MSHR only reloads (its preselected refill); a free one only allocates the new request (below), so the
      // allocation bits select on the MSHR's valid register, and the plan's repeat strobe carries no allocation term
      val tag_match = !lb_refill_tag_mismatch.get(i)
      m.io.allocate.bits.viewAsSupertype(chiselTypeOf(requests.io.data)) := Mux(m.io.status.valid, lb_refill.get(i), WireInit(new QueuedRequest(params), init = request.bits))
      m.io.allocate.bits.set := Mux(m.io.status.valid, m.io.status.bits.set, request.bits.set)
      m.io.allocate.bits.repeat := m.io.status.valid && tag_match
      m.io.allocate_repeat.get := sel && will_reload && tag_match
    } else {
      m.io.allocate.bits.viewAsSupertype(chiselTypeOf(requests.io.data)) := Mux(bypass, WireInit(new QueuedRequest(params), init = request.bits), requests.io.data)
      m.io.allocate.bits.set := m.io.status.bits.set
      m.io.allocate.bits.repeat := m.io.allocate.bits.tag === m.io.status.bits.tag
    }
    m.io.allocate.valid := sel && will_reload
  }

  val pop_index = OHToUInt(Cat(mshr_selectOH, mshr_selectOH, mshr_selectOH) & prio_requests)
  requests.io.pop.valid := will_pop
  requests.io.pop.bits  := pop_index
  requests.io.popOH.foreach(_ := Cat(mshr_selectOH, mshr_selectOH, mshr_selectOH) & prio_requests)

  // Reload from the Directory if the next MSHR operation changes tags
  val lb_tag_mismatch = lb_refill_tag_mismatch.map(v => (v & mshr_selectOH).orR).getOrElse(scheduleTag =/= requests.io.data.tag)
  val mshr_uses_directory_assuming_no_bypass = schedule.reload && may_pop && lb_tag_mismatch
  val mshr_uses_directory_for_lb = will_pop && lb_tag_mismatch
  val mshr_uses_directory = if (fastPop) will_reload && lb_tag_mismatch
                            else will_reload && scheduleTag =/= Mux(bypass, request.bits.tag, requests.io.data.tag)

  // Is there an MSHR free for this request?
  val mshr_validOH = Cat(mshrs.map(_.io.status.valid).reverse)
  val mshr_free = (~mshr_validOH & prioFilter).orR

  // Fanout the request to the appropriate handler (if any)
  val bypassQueue = schedule.reload && bypassMatches
  val request_alloc_cases =
     (alloc && !mshr_uses_directory_assuming_no_bypass && mshr_free) ||
     (nestB && !mshr_uses_directory_assuming_no_bypass && !bc_mshr.io.status.valid && !c_mshr.io.status.valid) ||
     (nestC && !mshr_uses_directory_assuming_no_bypass && !c_mshr.io.status.valid)
  // TimingL2FastPop: a request that would bypass the queues into its reloading MSHR is not taken this cycle (no push
  // either); next cycle that MSHR is free (fresh allocation) or busy with its refill (the request queues or blocks)
  request.ready := request_alloc_cases ||
                   (queue && (if (fastPop) !bypassQueue && requests.io.push.ready else bypassQueue || requests.io.push.ready))
  val alloc_uses_directory = request.valid && request_alloc_cases

  // When a request goes through, it will need to hit the Directory
  directory.io.read.valid := mshr_uses_directory || alloc_uses_directory
  directory.io.read.bits.set := Mux(mshr_uses_directory_for_lb, scheduleSet,          request.bits.set)
  directory.io.read.bits.tag := Mux(mshr_uses_directory_for_lb, lb_data.tag, request.bits.tag)

  // Enqueue the request if not bypassed directly into an MSHR
  requests.io.push.valid := request.valid && queue && !bypassQueue
  requests.io.push.bits.data  := request.bits
  requests.io.push.bits.index := Mux1H(
    request.bits.prio, Seq(
      OHToUInt(lowerMatches1 << params.mshrs*0),
      OHToUInt(lowerMatches1 << params.mshrs*1),
      OHToUInt(lowerMatches1 << params.mshrs*2)))
  requests.io.pushOH.foreach(_ := Cat(lowerMatches1 & Fill(params.mshrs, request.bits.prio(2)),
                                      lowerMatches1 & Fill(params.mshrs, request.bits.prio(1)),
                                      lowerMatches1 & Fill(params.mshrs, request.bits.prio(0))))

  val mshr_insertOH = ~(leftOR(~mshr_validOH) << 1) & ~mshr_validOH & prioFilter
  (mshr_insertOH.asBools zip mshrs) map { case (s, m) =>
    when (request.valid && alloc && s && !mshr_uses_directory_assuming_no_bypass) {
      m.io.allocate.valid := true.B
      if (!fastPop) { // TimingL2FastPop: a free MSHR's allocation bits are already the request (status.valid select)
        m.io.allocate.bits.viewAsSupertype(chiselTypeOf(request.bits)) := request.bits
        m.io.allocate.bits.repeat := false.B
      }
    }
  }

  when (request.valid && nestB && !bc_mshr.io.status.valid && !c_mshr.io.status.valid && !mshr_uses_directory_assuming_no_bypass) {
    bc_mshr.io.allocate.valid := true.B
    if (!fastPop) {
      bc_mshr.io.allocate.bits.viewAsSupertype(chiselTypeOf(request.bits)) := request.bits
      bc_mshr.io.allocate.bits.repeat := false.B
    }
    assert (!request.bits.prio(0))
  }
  bc_mshr.io.allocate.bits.prio(0) := false.B

  when (request.valid && nestC && !c_mshr.io.status.valid && !mshr_uses_directory_assuming_no_bypass) {
    c_mshr.io.allocate.valid := true.B
    if (!fastPop) {
      c_mshr.io.allocate.bits.viewAsSupertype(chiselTypeOf(request.bits)) := request.bits
      c_mshr.io.allocate.bits.repeat := false.B
    }
    assert (!request.bits.prio(0))
    assert (!request.bits.prio(1))
  }
  c_mshr.io.allocate.bits.prio(0) := false.B
  c_mshr.io.allocate.bits.prio(1) := false.B

  // Fanout the result of the Directory lookup
  val dirTarget = Mux(alloc, mshr_insertOH, Mux(nestB,(BigInt(1) << (params.mshrs-2)).U,(BigInt(1) << (params.mshrs-1)).U))
  val directoryFanout = params.dirReg(RegNext(Mux(mshr_uses_directory, mshr_selectOH, Mux(alloc_uses_directory, dirTarget, 0.U))))
  mshrs.zipWithIndex.foreach { case (m, i) =>
    m.io.directory.valid := directoryFanout(i)
    m.io.directory.bits := directory.io.result.bits
  }

  // L2ResponseBypass (FastHit): in the cycle the directory result of a fresh A-channel allocation returns, a clean hit
  // (AcquireBlock NtoB / NtoT, or Get; no probe needed, no BRANCH upgrade, no write bypass on the set) has its D -- the
  // one its MSHR would request a cycle later, with that MSHR as sink -- sent to SourceD now, when SourceD is idle, no
  // MSHR requests D, the target MSHR is not stalled by the BC / C MSHR and SourceD has no put / release write in
  // s2-s4. The MSHR latches its plan as usual with s_execute done (fast_taken). Hit A->D 4 -> 3.
  sourceD.io.req_cmp := scheduleD.bits
  if (params.micro.fastHit) {
    val fh_alloc = alloc_uses_directory && !mshr_uses_directory
    val fh_fresh = RegNext(fh_alloc, false.B)
    val fh_req   = RegEnable(request.bits, fh_alloc)
    val res      = directory.io.result.bits
    val fh_acq   = fh_req.opcode === AcquireBlock &&
                   (fh_req.param === TLPermissions.NtoB || fh_req.param === TLPermissions.NtoT)
    val fh_op    = fh_req.prio(0) && !fh_req.control.flush && !fh_req.control.invalidate &&
                   (fh_acq || fh_req.opcode === Get)
    val fh_needT = fh_acq && fh_req.param === TLPermissions.NtoT
    val fh_bit   = params.clientBit(fh_req.source)
    val fh_probe = (fh_needT || res.state === MetaData.TRUNK) && (res.clients & ~fh_bit) =/= 0.U
    val anyD     = mshrs.map(m => m.io.schedule.bits.d.valid).reduce(_||_)
    val fh_quiet = sourceD.io.req.ready && !anyD &&
                   !(Cat(mshr_stall.reverse) & directoryFanout).orR && sourceD.io.write_quiet
    // TimingL2SelCopy: the hit test (a not-quashed hit needing no BRANCH upgrade and no probe) per directory way beside
    // its tag compare (Directory.fastOk), not on the result's Mux1H-selected state / clients
    directory.io.fastNeedT.foreach(_ := fh_needT)
    directory.io.fastBit.foreach(_ := fh_bit)
    val fh_hit_ok = directory.io.fastOk.getOrElse(
                   res.hit && !res.quash && !(res.state === MetaData.BRANCH && fh_needT) && !fh_probe)
    val fh_fire  = fh_fresh && directory.io.result.valid && fh_op && fh_hit_ok && fh_quiet
    val fh_d = Wire(new SourceDRequest(params))
    fh_d.viewAsSupertype(new FullRequest(params)) := fh_req
    fh_d.sink    := OHToUInt(directoryFanout(params.mshrs-1, 0)) // (a fixed width for OHToUInt)
    fh_d.way     := res.way
    fh_d.bad     := false.B
    fh_d.promote := fh_req.opcode === AcquireBlock && fh_req.param === TLPermissions.NtoB &&
                    res.clients === 0.U && res.state === MetaData.TIP   // the MSHR's req_promoteT for a hit
    // TimingL2SelCopy: the request bits / fast slot select on anyD (an MSHR requests D: the registered d valids, no
    // grant). fh_fire needs !anyD and scheduleD.valid implies anyD, so they differ only when no request is presented
    // (anyD with the grant elsewhere); s1's bypass result in such an idle cycle is never used.
    val dSel = if (selCopy) anyD else scheduleD.valid
    sourceD.io.req.valid     := scheduleD.valid || fh_fire
    sourceD.io.req.bits      := Mux(dSel, scheduleD.bits, fh_d)  // fh_quiet excludes scheduleD.valid
    sourceD.io.req_fast_slot := !dSel
    mshrs.zipWithIndex.foreach { case (m, i) => m.io.fast_taken := fh_fire && directoryFanout(i) }
    assert(!(fh_fire && scheduleD.valid), "FastHit: a fast D in a cycle an MSHR sends one")
  } else {
    sourceD.io.req_fast_slot := false.B
    mshrs.foreach { m => m.io.fast_taken := false.B }
  }

  // Using directory result


  // Every directory read; the tracker reads the set's row alongside it.
  pfUse.io.read.valid := directory.io.read.valid
  pfUse.io.read.bits  := directory.io.read.bits.set

  // The scheduled MSHR, if it is an ABC MSHR, owns the write/repeat/finish events.
  val pfUse_sel = mshr_selectOH(nAbc - 1, 0)
  val pfUse_selAbc = pfUse_sel.orR
  pfUse.io.sel    := pfUse_sel
  pfUse.io.selSet := scheduleSet
  pfUse.io.finish := pfUse_selAbc && schedule.reload

  // Every directory write by an ABC MSHR, at enqueue: the tracker is never
  // older than the directory, so the directory's own write bypass needs no
  // copy here. A prefetch fill is a Hint's final write of a line it missed on
  // (the eviction write before it installs INVALID; so does a denied grant).
  val pfUse_brought = Mux1H(mshr_selectOH, mshrs.map(_.io.status.bits.is_hint)) &&
    schedule.dirNewLine && schedule.dir.bits.data.state =/= MetaData.INVALID
  pfUse.io.write.valid        := directory.io.write.fire && pfUse_selAbc
  pfUse.io.write.bits.way     := schedule.dir.bits.way
  pfUse.io.write.bits.brought := pfUse_brought
  pfUse.io.write.bits.newLine := schedule.dirNewLine
  pfUse.io.write.bits.oldTag  := schedule.dirOldTag
  pfUse.io.write.bits.newTag  := schedule.dir.bits.data.tag
  pfUse.io.write.bits.waited  := Mux1H(mshr_selectOH, pf_waited)
  // L2PageAhead: the writing (ABC) MSHR's request is an internal prefetch (beside pfUse_brought's is_hint select)
  pfUse.io.write.bits.internal.foreach(_ := Mux1H(pfUse_sel, abc_mshrs.map(_.io.status.bits.is_prefetch.get)))
  assert (!(directory.io.write.fire && !pfUse_selAbc && (schedule.dirNewLine || pfUse_brought)),
    "PrefetchUseTracker: a BC/C MSHR moved a line in or out of a set")

  // Lookups: every directory result for an ABC MSHR loads (fresh allocation)
  // or keeps (reload of a queued request for a different tag in the MSHR's own
  // set) that MSHR's row; demands, hit or miss, are counted. Request info is
  // delayed to meet the directory result.
  val pfUse_reload_req = Mux(bypass, WireInit(new QueuedRequest(params), init = request.bits), lb_data)
  val pfUse_lookup_req = Mux(mshr_uses_directory, pfUse_reload_req, WireInit(new QueuedRequest(params), init = request.bits))
  val pfUse_lookup_demand = params.dirReg(RegNext(directory.io.read.valid && pfUseIsDemand(pfUse_lookup_req), false.B))
  val pfUse_lookup_reload = params.dirReg(RegNext(mshr_uses_directory, false.B))
  val pfUse_lookup = params.dirReg(RegNext(pfUseAccess(pfUse_lookup_req, 0.U)))
  val pfUse_lookup_mshr = directoryFanout(nAbc - 1, 0)
  pfUse.io.lookup.valid := directory.io.result.valid && pfUse_lookup_mshr.orR
  pfUse.io.lookup.bits.mshr   := pfUse_lookup_mshr
  pfUse.io.lookup.bits.reload := pfUse_lookup_reload
  pfUse.io.lookup.bits.demand := pfUse_lookup_demand
  pfUse.io.lookup.bits.access := pfUse_lookup
  pfUse.io.lookup.bits.access.way := directory.io.result.bits.way
  pfUse.io.lookup.bits.access.hit := directory.io.result.bits.hit
  assert (!(pfUse_lookup_demand && directory.io.result.valid) || pfUse_lookup_mshr.orR,
    "PrefetchUseTracker: a demand lookup went to a BC/C MSHR")
  assert (pfUse.io.ready || !directory.io.read.valid)

  // Same-tag reload: the queued demand takes over the MSHR's line with no lookup.
  // TimingL2FastPop: no bypass, so the refill is lb_data and its tag check is the per-MSHR lb_refill_tag_mismatch,
  // compared from the queue-head and status registers ahead of the arbiter (the same value as comparing the two
  // Mux1H-selected tags behind it, which put a 20-bit compare after mshr_selectOH on the tracker / SRRIP repeat paths)
  val pfUse_repeat = if (fastPop) will_reload && !lb_tag_mismatch
                     else will_reload && scheduleTag === Mux(bypass, request.bits.tag, lb_data.tag)
  val scheduleWay = Mux1H(mshr_selectOH, mshrs.map(_.io.status.bits.way))
  pfUse.io.repeat.valid := pfUse_repeat && pfUseIsDemand(pfUse_reload_req) && pfUse_selAbc
  pfUse.io.repeat.bits  := pfUseAccess(pfUse_reload_req, scheduleWay)

  // L2HintDuelRRIP: SRRIP replacement ages per line and a stored victim per set, owned by the ABC MSHR working on the
  // set with the same timing as the tracker above (lookups, the scheduled MSHR's writes / repeat / finish)
  params.micro.rrip.foreach { rp =>
    val rrip = Module(new L2RripReplacer(params, nAbc, rp))
    assert (rrip.io.ready || !directory.io.read.valid, "L2 SRRIP: directory read before the replacer RAM wipe")
    rrip.io.read.valid := directory.io.read.valid
    rrip.io.read.bits  := directory.io.read.bits.set
    rrip.io.sel    := pfUse_sel
    rrip.io.selSet := scheduleSet
    rrip.io.finish := pfUse_selAbc && schedule.reload

    def rripOrdinaryA(r: QueuedRequest): Bool = r.prio(0) && !r.control.flush && !r.control.invalidate
    def rripAccess(r: QueuedRequest, way: UInt): L2RripAccess = {
      val a = Wire(new L2RripAccess(params))
      a.way  := way
      a.core := rripOrdinaryA(r) && r.opcode =/= Hint && !pfUseIsL1pf(r)
      a.l1pf := rripOrdinaryA(r) && pfUseIsL1pf(r)
      a
    }
    rrip.io.lookup.valid := directory.io.result.valid && pfUse_lookup_mshr.orR
    rrip.io.lookup.bits.mshr     := pfUse_lookup_mshr
    rrip.io.lookup.bits.reload   := pfUse_lookup_reload
    rrip.io.lookup.bits.ordinary := params.dirReg(RegNext(directory.io.read.valid && rripOrdinaryA(pfUse_lookup_req), false.B))
    rrip.io.lookup.bits.hit      := directory.io.result.bits.hit
    rrip.io.lookup.bits.access   := params.dirReg(RegNext(rripAccess(pfUse_lookup_req, 0.U)))
    rrip.io.lookup.bits.access.way := directory.io.result.bits.way
    directory.io.rripVictim.get := rrip.io.victim

    rrip.io.write.valid        := directory.io.write.fire && pfUse_selAbc
    rrip.io.write.bits.way     := schedule.dir.bits.way
    rrip.io.write.bits.invalid := schedule.dir.bits.data.state === MetaData.INVALID
    rrip.io.write.bits.newLine := schedule.dirNewLine
    rrip.io.write.bits.hint    := Mux1H(mshr_selectOH, mshrs.map(_.io.status.bits.is_hint))
    rrip.io.repeat.valid := pfUse_repeat && pfUseIsDemand(pfUse_reload_req) && pfUse_selAbc
    rrip.io.repeat.bits  := rripAccess(pfUse_reload_req, scheduleWay)
  }

  // TimingL2FastPop: the use counts come late (mshr_selectOH -> the scheduled MSHR's tracker row -> use bit), so each
  // counter takes ctr, ctr + 1 or ctr + 2 formed from its register in separate incrementer instances (one shared adder
  // behind the select was the 64-bit add after the count): the same value in the same cycle
  def lateAdd(ctr: UInt, inc: UInt): UInt = if (!fastPop) ctr + inc else {
    val sums = (1 until (1 << inc.getWidth)).map { k =>
      val m = Module(new SchedulerCounterInc(ctr.getWidth, k))
      m.io.in := ctr
      m.io.out
    }
    MuxLookup(inc, ctr)((1 until (1 << inc.getWidth)).map(_.U) zip sums)
  }
  ctr_pf_used_acquire   := lateAdd(ctr_pf_used_acquire, pfUse.io.usedAcquire)
  ctr_pf_used_get       := lateAdd(ctr_pf_used_get,     pfUse.io.usedGet)
  ctr_pf_used_l1pf      := lateAdd(ctr_pf_used_l1pf,    pfUse.io.usedL1pf)
  ctr_pf_used_waited    := lateAdd(ctr_pf_used_waited,  pfUse.io.usedWaited.asUInt)
  ctr_pf_evicted_unused := ctr_pf_evicted_unused + pfUse.io.evictUnused
  ctr_pf_filled                := ctr_pf_filled                + pfUse.io.filled
  ctr_l1pf_miss                := ctr_l1pf_miss                + pfUse.io.l1pfMiss
  ctr_pf_evicted_then_demanded := ctr_pf_evicted_then_demanded + pfUse.io.evictedThenDemanded
  ctr_demand_miss_read_data     := ctr_demand_miss_read_data     + pfUse.io.demandMissReadData
  ctr_demand_miss_read_instruct := ctr_demand_miss_read_instruct + pfUse.io.demandMissReadInstr
  ctr_demand_miss_write         := ctr_demand_miss_write         + pfUse.io.demandMissWrite

  // All L2 traffic from the inner side: every A-channel request accepted
  // (core and L1D-prefetcher Acquires, Gets, Hints, Puts, atomics), and every
  // directory lookup by one of them that misses (fresh allocations and
  // different-tag reloads, as for the tracker's lookups).
  val evt_total_access = sinkA.io.req.fire
  val l2_lookup_a = params.dirReg(RegNext(directory.io.read.valid && pfUse_lookup_req.prio(0) &&
    !pfUse_lookup_req.control.flush && !pfUse_lookup_req.control.invalidate, false.B))
  val evt_miss = l2_lookup_a && directory.io.result.valid && !directory.io.result.bits.hit
  when (evt_total_access) { ctr_total_accesses := ctr_total_accesses + 1.U }
  when (evt_miss)         { ctr_misses         := ctr_misses         + 1.U }

  // Store upgrade: a core Acquire BtoT (the L1 holds the line read-only and
  // needs write permission). Counted once per request as SinkA accepts it. A
  // permission miss in the L1; in an inclusive L2 the line is resident, so it
  // is an L2 hit and not part of l2_misses.
  val evt_demand_upgrade = sinkA.io.req.fire &&
    (sinkA.io.req.bits.opcode === AcquireBlock || sinkA.io.req.bits.opcode === AcquirePerm) &&
    sinkA.io.req.bits.param === TLPermissions.BtoT && !pfUseIsL1pf(sinkA.io.req.bits)
  when (evt_demand_upgrade) {
    ctr_demand_miss_upgrade := ctr_demand_miss_upgrade + 1.U
  }

  // Eviction counters: detect when a Release (not ProbeAck) fires on the schedule
  // Release opcodes have bit 1 set (Release=6=0b110, ReleaseData=7=0b111)
  val evt_eviction = mshr_request.orR && schedule.c.valid && schedule.c.bits.opcode(1)
  when (evt_eviction && schedule.c.bits.dirty) {
    ctr_evictions_dirty := ctr_evictions_dirty + 1.U
  }
  when (evt_eviction && !schedule.c.bits.dirty) {
    ctr_evictions_clean := ctr_evictions_clean + 1.U
  }

  // MSHR utilization: occupancy sum and full cycles (abc MSHRs only)
  val abc_mshr_valid = abc_mshrs.map(_.io.status.valid)
  ctr_mshr_occupancy_sum := ctr_mshr_occupancy_sum + PopCount(abc_mshr_valid)
  when (abc_mshr_valid.reduce(_ && _)) {
    ctr_mshr_full_cycles := ctr_mshr_full_cycles + 1.U
  }

  // L2PageAhead (struct design, l2): admission of the engine's internal prefetches, which enter through SinkX's own
  // prefetch queue (the request mux, its SinkC > SinkX > SinkA priority and the request ListBuffer are unchanged). SinkX
  // presents one only when pf_allowed, a register: in the previous cycle SinkA had no request, at least minFreeMshrs
  // ABC MSHRs were free, fewer than maxInflightPerBank held internal prefetches, and SinkX presented no prefetch (so
  // the counts always include the last one taken). A demand that meets a presented prefetch waits one cycle at most:
  // its valid drops pf_allowed for the next. A prefetch whose set is busy queues like an A request.
  params.micro.pageAhead.foreach { pa =>
    val pf_inflight = PopCount(abc_mshrs.map(m => m.io.status.valid && m.io.status.bits.is_prefetch.get))
    val pf_shown    = sinkX.io.req.valid && sinkX.io.req.bits.isPrefetch
    val pf_allowed  = RegNext(!sinkA.io.req.valid && !pf_shown &&
      PopCount(abc_mshr_valid) <= (nAbc - pa.minFreeMshrs).U && pf_inflight < pa.maxInflightPerBank.U, false.B)
    sinkX.io.pf.get <> io.pfReq.get
    sinkX.io.pfAllowed.get := pf_allowed
    // The tracker registers these where they are produced
    io.pfTrain.get := pfUse.io.pfTrain.get
    io.pfFills.get := pfUse.io.pfFilled.get
    io.pfUses.get  := pfUse.io.pfUsed.get
  }

  // Set conflict stall cycles: any ABC MSHR stalled due to BC/C pre-emption
  when (stall_abc.reduce(_ || _)) {
    ctr_set_conflict_stall_cycles := ctr_set_conflict_stall_cycles + 1.U
  }

  // Bank conflict cycles: any BankedStore port valid but blocked by higher priority
  val evt_bank_conflict =
    (bankedStore.io.sinkC_adr.valid && !bankedStore.io.sinkC_adr.ready) ||
    (bankedStore.io.sinkD_adr.valid && !bankedStore.io.sinkD_adr.ready) ||
    (bankedStore.io.sourceC_adr.valid && !bankedStore.io.sourceC_adr.ready) ||
    (bankedStore.io.sourceD_radr.valid && !bankedStore.io.sourceD_radr.ready) ||
    (bankedStore.io.sourceD_wadr.valid && !bankedStore.io.sourceD_wadr.ready)
  when (evt_bank_conflict) {
    ctr_bank_conflict_cycles := ctr_bank_conflict_cycles + 1.U
  }

  // L2 demand miss pending: any demand (non-hint) MSHR with an Acquire outstanding to outer
  // memory (Acquire sent, first Grant beat not yet received). Excludes pre-acquire setup
  // time (eviction, inner probes). Includes permission-upgrade Acquires (BRANCH→needT).
  val demand_miss_pending = abc_mshrs.map(m =>
    m.io.status.valid && !m.io.status.bits.is_hint && m.io.status.bits.waiting_on_grant
  ).reduce(_ || _)
  when (demand_miss_pending) {
    ctr_demand_miss_pending := ctr_demand_miss_pending + 1.U
  }

  // AutoCounter (PerfCounter) annotations for FireSim
  val evt_prefetch_req     = sinkA.io.req.fire && sinkA.io.req.bits.opcode === Hint

  PerfCounter(evt_prefetch_req,         "l2_pf_hint_req_accepted",       "L2 prefetch Hint requests accepted (SinkA)")

  // PerfCounter annotations for new counters
  val evt_evict_dirty_pc = evt_eviction && schedule.c.bits.dirty
  val evt_evict_clean_pc = evt_eviction && !schedule.c.bits.dirty
  val evt_mshr_full_pc = abc_mshr_valid.reduce(_ && _)
  val evt_set_conflict_stall_pc = stall_abc.reduce(_ || _)

  PerfCounter(evt_total_access,            "total_l2_accesses",                 "L2 A-channel requests accepted (all inner traffic, incl. Hints)")
  PerfCounter(evt_miss,                    "l2_misses",                         "L2 A-channel lookups that miss (all inner traffic, incl. Hints)")
  PerfCounter(evt_evict_dirty_pc,          "l2_evictions_dirty",                "L2 dirty evictions (writeback to memory)")
  PerfCounter(evt_evict_clean_pc,          "l2_evictions_clean",                "L2 clean evictions (silent drop)")
  // Note: mshr_occupancy_sum is an accumulator (not a boolean event), tracked only via register counter
  PerfCounter(evt_mshr_full_pc,            "l2_mshr_full_cycles",               "L2 cycles where all ABC MSHRs are occupied")
  PerfCounter(evt_set_conflict_stall_pc,   "l2_set_conflict_stall_cycles",      "L2 cycles where ABC MSHR stalled by BC/C set conflict")
  PerfCounter(evt_bank_conflict,           "l2_bank_conflict_cycles",           "L2 cycles where BankedStore port blocked by higher priority")
  PerfCounter(pfUse.io.usedAcquire,        "l2_pf_used_acquire",                "L2 prefetched lines first used by a core Acquire (L1D demand)")
  PerfCounter(pfUse.io.usedGet,            "l2_pf_used_get",                    "L2 prefetched lines first used by a Get (L1I)")
  PerfCounter(pfUse.io.usedL1pf,           "l2_pf_used_l1pf",                   "L2 prefetched lines first pulled up by the L1D prefetcher")
  PerfCounter(pfUse.io.usedWaited,         "l2_pf_used_waited",                 "L2 prefetched lines first used by a demand that waited on the in-flight prefetch")
  PerfCounter(pfUse.io.evictUnused,        "l2_pf_evicted_unused",              "L2 prefetched lines evicted before any use")
  PerfCounter(pfUse.io.filled,             "l2_pf_filled",                      "L2 lines installed by a prefetch (any path)")
  PerfCounter(pfUse.io.l1pfMiss,           "l2_l1pf_miss",                      "L2 lookups by L1D-prefetcher Acquires that miss")
  PerfCounter(pfUse.io.evictedThenDemanded,"l2_pf_evicted_then_demanded",       "L2 prefetched lines evicted unused, then missed on by a demand (per-set ghost; lower bound)")
  PerfCounter(pfUse.io.demandMissReadData, "l2_demand_miss_read_data",          "L2 core-demand misses for an Acquire NtoB (L1D load)")
  PerfCounter(pfUse.io.demandMissReadInstr,"l2_demand_miss_read_instruct",      "L2 core-demand misses for a Get (L1I fetch)")
  PerfCounter(pfUse.io.demandMissWrite,    "l2_demand_miss_write",              "L2 core-demand misses for an Acquire NtoT/BtoT (store)")
  PerfCounter(evt_demand_upgrade,          "l2_demand_miss_upgrade",            "L2 core Acquire BtoT accepted (store to a line the L1 holds read-only; an L2 hit)")

  // MSHR response meta-data fetch
  sinkC.io.way :=
    Mux(bc_mshr.io.status.valid && bc_mshr.io.status.bits.set === sinkC.io.set,
      bc_mshr.io.status.bits.way,
      Mux1H(abc_mshrs.map(m => m.io.status.valid && m.io.status.bits.set === sinkC.io.set),
            abc_mshrs.map(_.io.status.bits.way)))
  sinkD.io.way := VecInit(mshrs.map(_.io.status.bits.way))(sinkD.io.source)
  sinkD.io.set := VecInit(mshrs.map(_.io.status.bits.set))(sinkD.io.source)
  // L2ResponseBypass (FillForward): the refill's MSHR offers its inner response (in parallel with the way / set muxes)
  val fwd_st = VecInit(mshrs.map(_.io.status.bits))(sinkD.io.source)
  sinkD.io.fwd_ok     := params.micro.fillForward.B && fwd_st.fwd_ok && sinkD.io.source < params.mshrs.U
  sinkD.io.fwd_opcode := fwd_st.fwd_opcode
  sinkD.io.fwd_param  := fwd_st.fwd_param
  sinkD.io.fwd_size   := fwd_st.fwd_size
  sinkD.io.fwd_source := fwd_st.fwd_source
  mshrs.zipWithIndex.foreach { case (m, i) => m.io.fwd_taken := sinkD.io.fwd_taken && sinkD.io.source === i.U }

  // Beat buffer connections between components
  sinkA.io.pb_pop <> sourceD.io.pb_pop
  sourceD.io.pb_beat := sinkA.io.pb_beat
  sinkC.io.rel_pop <> sourceD.io.rel_pop
  sourceD.io.rel_beat := sinkC.io.rel_beat

  // BankedStore ports
  bankedStore.io.sinkC_adr <> sinkC.io.bs_adr
  bankedStore.io.sinkC_dat := sinkC.io.bs_dat
  bankedStore.io.sinkD_adr <> sinkD.io.bs_adr
  bankedStore.io.sinkD_dat := sinkD.io.bs_dat
  bankedStore.io.sourceC_adr <> sourceC.io.bs_adr
  bankedStore.io.sourceD_radr <> sourceD.io.bs_radr
  bankedStore.io.sourceD_wadr <> sourceD.io.bs_wadr
  bankedStore.io.sourceD_wdat := sourceD.io.bs_wdat
  sourceC.io.bs_dat := bankedStore.io.sourceC_dat
  sourceD.io.bs_rdat := bankedStore.io.sourceD_rdat

  // SourceD data hazard interlock
  sourceD.io.evict_req := sourceC.io.evict_req
  sourceD.io.grant_req := sinkD  .io.grant_req
  sourceC.io.evict_safe := sourceD.io.evict_safe
  sinkD  .io.grant_safe := sourceD.io.grant_safe

  private def afmt(x: AddressSet) = s"""{"base":${x.base},"mask":${x.mask}}"""
  private def addresses = params.inner.manager.managers.flatMap(_.address).map(afmt _).mkString(",")
  private def setBits = params.addressMapping.drop(params.offsetBits).take(params.setBits).mkString(",")
  private def tagBits = params.addressMapping.drop(params.offsetBits + params.setBits).take(params.tagBits).mkString(",")
  private def simple = s""""reset":"${reset.pathName}","tagBits":[${tagBits}],"setBits":[${setBits}],"blockBytes":${params.cache.blockBytes},"ways":${params.cache.ways}"""

  // Wire L2 counter output Vec for TMA integration
  // Order must match InclusiveCacheParameters.L2_NUM_COUNTERS and tma_counters.h
  io.l2Counters := VecInit(Seq(
    ctr_pf_hint_req_accepted,              //  0: l2_pf_hint_req_accepted
    ctr_pf_filled,                         //  1: l2_pf_filled
    ctr_misses,                            //  2: l2_misses
    ctr_total_accesses,                    //  3: total_l2_accesses
    ctr_evictions_dirty,                   //  4: l2_evictions_dirty
    ctr_evictions_clean,                   //  5: l2_evictions_clean
    ctr_pf_evicted_then_demanded,          //  6: l2_pf_evicted_then_demanded
    ctr_mshr_occupancy_sum,                //  7: l2_mshr_occupancy_sum
    ctr_mshr_full_cycles,                  //  8: l2_mshr_full_cycles
    ctr_set_conflict_stall_cycles,         //  9: l2_set_conflict_stall_cycles
    ctr_bank_conflict_cycles,              // 10: l2_bank_conflict_cycles
    ctr_demand_miss_pending,               // 11: l2_demand_miss_pending
    ctr_pf_used_acquire,                   // 12: l2_pf_used_acquire
    ctr_pf_used_get,                       // 13: l2_pf_used_get
    ctr_pf_used_l1pf,                      // 14: l2_pf_used_l1pf
    ctr_pf_used_waited,                    // 15: l2_pf_used_waited
    ctr_pf_evicted_unused,                 // 16: l2_pf_evicted_unused
    ctr_l1pf_miss,                         // 17: l2_l1pf_miss
    ctr_demand_miss_read_data,             // 18: l2_demand_miss_read_data
    ctr_demand_miss_read_instruct,         // 19: l2_demand_miss_read_instruct
    ctr_demand_miss_write,                 // 20: l2_demand_miss_write
    ctr_demand_miss_upgrade                // 21: l2_demand_miss_upgrade
  ))

  def json: String = s"""{"addresses":[${addresses}],${simple},"directory":${directory.json},"subbanks":${bankedStore.json}}"""
}

// TimingL2SelCopy: the scheduler's MSHR round-robin grant (the same function as mshr_selectOH) in its own instance
class SchedulerGrant(n: Int) extends Module
{
  val io = IO(new Bundle {
    val request = Input(UInt(n.W))
    val filter  = Input(UInt(n.W))
    val grant   = Output(UInt(n.W))
  })
  val robin_request = Cat(io.request, io.request & io.filter)
  val selectOH2 = ~(leftOR(robin_request) << 1) & robin_request
  io.grant := selectOH2(2*n-1, n) | selectOH2(n-1, 0)
}

// TimingL2FastPop: a counter's constant increment in its own instance (hierarchy is kept, so synthesis cannot merge
// the instances into one adder behind the late count select)
class SchedulerCounterInc(w: Int, k: Int) extends Module
{
  val io = IO(new Bundle {
    val in  = Input(UInt(w.W))
    val out = Output(UInt(w.W))
  })
  io.out := io.in + k.U
}
