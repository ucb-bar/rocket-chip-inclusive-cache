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

// Print L2 counters once at end-of-sim (RTL sim).
class PrefetchCounterFinalPrint extends BlackBox with HasBlackBoxInline {
  val io = IO(new Bundle {
    // Prefetch (Hint) request-level counters (sinkA)
    val ctr_pf_hint_req_accepted       = Input(UInt(64.W))
    val ctr_pf_hint_req_blocked_cycles = Input(UInt(64.W))
    // Prefetch (Hint) allocation outcomes (only when a Hint allocates a fresh MSHR)
    val ctr_pf_hint_alloc_dir_miss     = Input(UInt(64.W))
    val ctr_pf_hint_alloc_dir_hit      = Input(UInt(64.W))
    // Demand outcomes (only when a demand allocates a fresh MSHR)
    val ctr_demand_alloc_dir_miss               = Input(UInt(64.W))
    val ctr_demand_alloc_dir_hit_on_prefetched  = Input(UInt(64.W))
    val ctr_demand_alloc_dir_hit_on_pf_brought  = Input(UInt(64.W))
    // Late prefetch (demand queues behind in-flight Hint MSHR)
    val ctr_demand_queued_behind_prefetch = Input(UInt(64.W))
    // Demand hit on non-prefetched line
    val ctr_demand_alloc_dir_hit_regular = Input(UInt(64.W))
    // Secondary misses (queued behind existing MSHR)
    val ctr_secondary_misses = Input(UInt(64.W))
    // Eviction counters
    val ctr_evictions_dirty      = Input(UInt(64.W))
    val ctr_evictions_clean      = Input(UInt(64.W))
    val ctr_evictions_prefetched = Input(UInt(64.W))
    // MSHR utilization
    val ctr_mshr_occupancy_sum = Input(UInt(64.W))
    val ctr_mshr_full_cycles   = Input(UInt(64.W))
    // Stall counters
    val ctr_set_conflict_stall_cycles = Input(UInt(64.W))
    val ctr_bank_conflict_cycles      = Input(UInt(64.W))
    // TMA L2 miss pending
    val ctr_demand_miss_pending       = Input(UInt(64.W))
  })
  setInline("PrefetchCounterFinalPrint.sv",
    s"""|module PrefetchCounterFinalPrint(
        |  input [63:0] ctr_pf_hint_req_accepted,
        |  input [63:0] ctr_pf_hint_req_blocked_cycles,
        |  input [63:0] ctr_pf_hint_alloc_dir_miss,
        |  input [63:0] ctr_pf_hint_alloc_dir_hit,
        |  input [63:0] ctr_demand_alloc_dir_miss,
        |  input [63:0] ctr_demand_alloc_dir_hit_on_prefetched,
        |  input [63:0] ctr_demand_alloc_dir_hit_on_pf_brought,
        |  input [63:0] ctr_demand_queued_behind_prefetch,
        |  input [63:0] ctr_demand_alloc_dir_hit_regular,
        |  input [63:0] ctr_secondary_misses,
        |  input [63:0] ctr_evictions_dirty,
        |  input [63:0] ctr_evictions_clean,
        |  input [63:0] ctr_evictions_prefetched,
        |  input [63:0] ctr_mshr_occupancy_sum,
        |  input [63:0] ctr_mshr_full_cycles,
        |  input [63:0] ctr_set_conflict_stall_cycles,
        |  input [63:0] ctr_bank_conflict_cycles,
        |  input [63:0] ctr_demand_miss_pending
        |);
        |`ifndef SYNTHESIS
        |  final begin
        |    $$display("L2_PREFETCH_FINAL pf_hint_req_accepted=%0d pf_hint_req_blocked_cycles=%0d pf_hint_alloc_dir_miss=%0d pf_hint_alloc_dir_hit=%0d demand_alloc_dir_miss=%0d demand_alloc_dir_hit_on_prefetched=%0d demand_alloc_dir_hit_on_pf_brought=%0d demand_queued_behind_prefetch=%0d",
        |      ctr_pf_hint_req_accepted, ctr_pf_hint_req_blocked_cycles,
        |      ctr_pf_hint_alloc_dir_miss, ctr_pf_hint_alloc_dir_hit,
        |      ctr_demand_alloc_dir_miss, ctr_demand_alloc_dir_hit_on_prefetched, ctr_demand_alloc_dir_hit_on_pf_brought,
        |      ctr_demand_queued_behind_prefetch);
        |    $$display("L2_CACHE_FINAL demand_hit_regular=%0d secondary_misses=%0d evictions_dirty=%0d evictions_clean=%0d evictions_prefetched=%0d mshr_occupancy_sum=%0d mshr_full_cycles=%0d set_conflict_stall_cycles=%0d bank_conflict_cycles=%0d demand_miss_pending=%0d",
        |      ctr_demand_alloc_dir_hit_regular, ctr_secondary_misses,
        |      ctr_evictions_dirty, ctr_evictions_clean, ctr_evictions_prefetched,
        |      ctr_mshr_occupancy_sum, ctr_mshr_full_cycles,
        |      ctr_set_conflict_stall_cycles, ctr_bank_conflict_cycles,
        |      ctr_demand_miss_pending);
        |  end
        |`endif
        |endmodule
        |""".stripMargin)
}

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
    val trigger = Input(Bool()) // for testing: trigger to print prefetch counters
    // L2 performance counter output for TMA integration
    val l2Counters = Output(Vec(InclusiveCacheParameters.L2_NUM_COUNTERS, UInt(64.W)))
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
  io.in.d <> sourceD.io.d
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
  sinkX.io.x <> io.req

  io.out.b.ready := true.B // disconnected

  // Prefetch/demand performance counters (naming convention: domain_action_condition)
  // NOTE: allocation-scoped counters only increment when a request ALLOCATES a fresh MSHR
  // (requests that queue behind an existing same-set MSHR are not counted there).
  val ctr_pf_hint_req_accepted       = RegInit(0.U(64.W))
  val ctr_pf_hint_req_blocked_cycles = RegInit(0.U(64.W))
  val ctr_pf_hint_alloc_dir_miss     = RegInit(0.U(64.W))
  val ctr_pf_hint_alloc_dir_hit      = RegInit(0.U(64.W))
  val ctr_demand_alloc_dir_miss              = RegInit(0.U(64.W))
  val ctr_demand_alloc_dir_hit_on_prefetched = RegInit(0.U(64.W))
  val ctr_demand_alloc_dir_hit_on_pf_brought = RegInit(0.U(64.W))
  val ctr_demand_queued_behind_prefetch      = RegInit(0.U(64.W))
  // New counters: demand hit regular, secondary misses, eviction, MSHR utilization, stalls
  val ctr_demand_alloc_dir_hit_regular       = RegInit(0.U(64.W))
  val ctr_secondary_misses                   = RegInit(0.U(64.W))
  val ctr_evictions_dirty                    = RegInit(0.U(64.W))
  val ctr_evictions_clean                    = RegInit(0.U(64.W))
  val ctr_evictions_prefetched               = RegInit(0.U(64.W))
  val ctr_mshr_occupancy_sum                 = RegInit(0.U(64.W))
  val ctr_mshr_full_cycles                   = RegInit(0.U(64.W))
  val ctr_set_conflict_stall_cycles          = RegInit(0.U(64.W))
  val ctr_bank_conflict_cycles               = RegInit(0.U(64.W))
  val ctr_demand_miss_pending                = RegInit(0.U(64.W))

  // Prefetch Hint requests accepted by SinkA (L2)
  when (sinkA.io.req.fire && sinkA.io.req.bits.opcode === Hint) {
    ctr_pf_hint_req_accepted := ctr_pf_hint_req_accepted + 1.U
  }

  // Prefetch Hint backpressure cycles (Hint valid but not ready)
  when (sinkA.io.req.valid && sinkA.io.req.bits.opcode === Hint && !sinkA.io.req.ready) {
    ctr_pf_hint_req_blocked_cycles := ctr_pf_hint_req_blocked_cycles + 1.U
  }

  val directory = Module(new Directory(params))
  val bankedStore = Module(new BankedStore(params))
  val requests = Module(new ListBuffer(ListBufferParameters(new QueuedRequest(params), 3*params.mshrs, params.secondary, false)))
  val mshrs = Seq.fill(params.mshrs) { Module(new MSHR(params)) }
  val abc_mshrs = mshrs.init.init
  val bc_mshr = mshrs.init.last
  val c_mshr = mshrs.last
  val nestedwb = Wire(new NestedWriteback(params))

  // Deliver messages from Sinks to MSHRs
  mshrs.zipWithIndex.foreach { case (m, i) =>
    m.io.sinkc.valid := sinkC.io.resp.valid && sinkC.io.resp.bits.set === m.io.status.bits.set
    m.io.sinkd.valid := sinkD.io.resp.valid && sinkD.io.resp.bits.source === i.U
    m.io.sinke.valid := sinkE.io.resp.valid && sinkE.io.resp.bits.sink   === i.U
    m.io.sinkc.bits := sinkC.io.resp.bits
    m.io.sinkd.bits := sinkD.io.resp.bits
    m.io.sinke.bits := sinkE.io.resp.bits
    m.io.nestedwb := nestedwb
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

  // Fill in which MSHR sends the request
  schedule.a.bits.source := mshr_select
  schedule.c.bits.source := Mux(schedule.c.bits.opcode(1), mshr_select, 0.U) // only set for Release[Data] not ProbeAck[Data]
  schedule.d.bits.sink   := mshr_select

  sourceA.io.req.valid := schedule.a.valid
  sourceB.io.req.valid := schedule.b.valid
  sourceC.io.req.valid := schedule.c.valid
  sourceD.io.req.valid := schedule.d.valid
  sourceE.io.req.valid := schedule.e.valid
  sourceX.io.req.valid := schedule.x.valid

  sourceA.io.req.bits.viewAsSupertype(chiselTypeOf(schedule.a.bits)) := schedule.a.bits
  sourceB.io.req.bits.viewAsSupertype(chiselTypeOf(schedule.b.bits)) := schedule.b.bits
  sourceC.io.req.bits.viewAsSupertype(chiselTypeOf(schedule.c.bits)) := schedule.c.bits
  sourceD.io.req.bits.viewAsSupertype(chiselTypeOf(schedule.d.bits)) := schedule.d.bits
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

  // Late prefetch — demand request queues behind in-flight prefetch MSHR
  val matched_mshr_is_hint = Mux1H(lowerMatches1, mshrs.map(_.io.status.bits.is_hint))
  when (request.valid && request.ready && queue && request.bits.prio(0) &&
        request.bits.opcode =/= Hint && matched_mshr_is_hint) {
    ctr_demand_queued_behind_prefetch := ctr_demand_queued_behind_prefetch + 1.U
  }

  // Secondary miss — any request queued behind an existing same-set MSHR
  when (request.valid && request.ready && queue) {
    ctr_secondary_misses := ctr_secondary_misses + 1.U
  }

  // If this goes to the scheduled MSHR, it may need to be bypassed
  // Alternatively, the MSHR may be refilled from a request queued in the ListBuffer
  val selected_requests = Cat(mshr_selectOH, mshr_selectOH, mshr_selectOH) & requests.io.valid
  val a_pop = selected_requests((0 + 1) * params.mshrs - 1, 0 * params.mshrs).orR
  val b_pop = selected_requests((1 + 1) * params.mshrs - 1, 1 * params.mshrs).orR
  val c_pop = selected_requests((2 + 1) * params.mshrs - 1, 2 * params.mshrs).orR
  val bypassMatches = (mshr_selectOH & lowerMatches1).orR &&
                      Mux(c_pop || request.bits.prio(2), !c_pop, Mux(b_pop || request.bits.prio(1), !b_pop, !a_pop))
  val may_pop = a_pop || b_pop || c_pop
  val bypass = request.valid && queue && bypassMatches
  val will_reload = schedule.reload && (may_pop || bypass)
  val will_pop = schedule.reload && may_pop && !bypass

  params.ccover(mshr_selectOH.orR && bypass, "SCHEDULER_BYPASS", "Bypass new request directly to conflicting MSHR")
  params.ccover(mshr_selectOH.orR && will_reload, "SCHEDULER_RELOAD", "Back-to-back service of two requests")
  params.ccover(mshr_selectOH.orR && will_pop, "SCHEDULER_POP", "Service of a secondary miss")

  // Repeat the above logic, but without the fan-in
  mshrs.zipWithIndex.foreach { case (m, i) =>
    val sel = mshr_selectOH(i)
    m.io.schedule.ready := sel
    val a_pop = requests.io.valid(params.mshrs * 0 + i)
    val b_pop = requests.io.valid(params.mshrs * 1 + i)
    val c_pop = requests.io.valid(params.mshrs * 2 + i)
    val bypassMatches = lowerMatches1(i) &&
                        Mux(c_pop || request.bits.prio(2), !c_pop, Mux(b_pop || request.bits.prio(1), !b_pop, !a_pop))
    val may_pop = a_pop || b_pop || c_pop
    val bypass = request.valid && queue && bypassMatches
    val will_reload = m.io.schedule.bits.reload && (may_pop || bypass)
    m.io.allocate.bits.viewAsSupertype(chiselTypeOf(requests.io.data)) := Mux(bypass, WireInit(new QueuedRequest(params), init = request.bits), requests.io.data)
    m.io.allocate.bits.set := m.io.status.bits.set
    m.io.allocate.bits.repeat := m.io.allocate.bits.tag === m.io.status.bits.tag
    m.io.allocate.valid := sel && will_reload
  }

  // Determine which of the queued requests to pop (supposing will_pop)
  val prio_requests = ~(~requests.io.valid | (requests.io.valid >> params.mshrs) | (requests.io.valid >> 2*params.mshrs))
  val pop_index = OHToUInt(Cat(mshr_selectOH, mshr_selectOH, mshr_selectOH) & prio_requests)
  requests.io.pop.valid := will_pop
  requests.io.pop.bits  := pop_index

  // Reload from the Directory if the next MSHR operation changes tags
  val lb_tag_mismatch = scheduleTag =/= requests.io.data.tag
  val mshr_uses_directory_assuming_no_bypass = schedule.reload && may_pop && lb_tag_mismatch
  val mshr_uses_directory_for_lb = will_pop && lb_tag_mismatch
  val mshr_uses_directory = will_reload && scheduleTag =/= Mux(bypass, request.bits.tag, requests.io.data.tag)

  // Is there an MSHR free for this request?
  val mshr_validOH = Cat(mshrs.map(_.io.status.valid).reverse)
  val mshr_free = (~mshr_validOH & prioFilter).orR

  // Fanout the request to the appropriate handler (if any)
  val bypassQueue = schedule.reload && bypassMatches
  val request_alloc_cases =
     (alloc && !mshr_uses_directory_assuming_no_bypass && mshr_free) ||
     (nestB && !mshr_uses_directory_assuming_no_bypass && !bc_mshr.io.status.valid && !c_mshr.io.status.valid) ||
     (nestC && !mshr_uses_directory_assuming_no_bypass && !c_mshr.io.status.valid)
  request.ready := request_alloc_cases || (queue && (bypassQueue || requests.io.push.ready))
  val alloc_uses_directory = request.valid && request_alloc_cases

  // When a request goes through, it will need to hit the Directory
  directory.io.read.valid := mshr_uses_directory || alloc_uses_directory
  directory.io.read.bits.set := Mux(mshr_uses_directory_for_lb, scheduleSet,          request.bits.set)
  directory.io.read.bits.tag := Mux(mshr_uses_directory_for_lb, requests.io.data.tag, request.bits.tag)

  // Enqueue the request if not bypassed directly into an MSHR
  requests.io.push.valid := request.valid && queue && !bypassQueue
  requests.io.push.bits.data  := request.bits
  requests.io.push.bits.index := Mux1H(
    request.bits.prio, Seq(
      OHToUInt(lowerMatches1 << params.mshrs*0),
      OHToUInt(lowerMatches1 << params.mshrs*1),
      OHToUInt(lowerMatches1 << params.mshrs*2)))

  val mshr_insertOH = ~(leftOR(~mshr_validOH) << 1) & ~mshr_validOH & prioFilter
  (mshr_insertOH.asBools zip mshrs) map { case (s, m) =>
    when (request.valid && alloc && s && !mshr_uses_directory_assuming_no_bypass) {
      m.io.allocate.valid := true.B
      m.io.allocate.bits.viewAsSupertype(chiselTypeOf(request.bits)) := request.bits
      m.io.allocate.bits.repeat := false.B
    }
  }

  when (request.valid && nestB && !bc_mshr.io.status.valid && !c_mshr.io.status.valid && !mshr_uses_directory_assuming_no_bypass) {
    bc_mshr.io.allocate.valid := true.B
    bc_mshr.io.allocate.bits.viewAsSupertype(chiselTypeOf(request.bits)) := request.bits
    bc_mshr.io.allocate.bits.repeat := false.B
    assert (!request.bits.prio(0))
  }
  bc_mshr.io.allocate.bits.prio(0) := false.B

  when (request.valid && nestC && !c_mshr.io.status.valid && !mshr_uses_directory_assuming_no_bypass) {
    c_mshr.io.allocate.valid := true.B
    c_mshr.io.allocate.bits.viewAsSupertype(chiselTypeOf(request.bits)) := request.bits
    c_mshr.io.allocate.bits.repeat := false.B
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

  // Using directory result
  val alloc_is_hint   = params.dirReg(RegNext(alloc_uses_directory && request.bits.opcode === Hint && request.bits.prio(0)))
  val alloc_is_demand = params.dirReg(RegNext(alloc_uses_directory && request.bits.opcode =/= Hint && request.bits.prio(0) && !request.bits.control.flush && !request.bits.control.invalidate))

  // Prefetch miss (Hint allocated MSHR, directory says miss: prefetching data not in L2)
  when (alloc_is_hint && directory.io.result.valid && !directory.io.result.bits.hit) {
    ctr_pf_hint_alloc_dir_miss := ctr_pf_hint_alloc_dir_miss + 1.U
  }
  // Prefetch hit (Hint allocated MSHR, directory says hit: data already in L2)
  when (alloc_is_hint && directory.io.result.valid && directory.io.result.bits.hit) {
    ctr_pf_hint_alloc_dir_hit := ctr_pf_hint_alloc_dir_hit + 1.U
  }
  // Demand hit on prefetched line (line marked prefetched in directory)
  when (alloc_is_demand && directory.io.result.valid && directory.io.result.bits.hit && directory.io.result.bits.prefetched) {
    ctr_demand_alloc_dir_hit_on_prefetched := ctr_demand_alloc_dir_hit_on_prefetched + 1.U
  }
  // Demand miss (demand allocates MSHR, directory miss)
  when (alloc_is_demand && directory.io.result.valid && !directory.io.result.bits.hit) {
    ctr_demand_alloc_dir_miss := ctr_demand_alloc_dir_miss + 1.U
  }
  // Demand hit on line that a prefetch actually brought in (the prefetch itself missed)
  when (alloc_is_demand && directory.io.result.valid && directory.io.result.bits.hit && directory.io.result.bits.prefetch_brought) {
    ctr_demand_alloc_dir_hit_on_pf_brought := ctr_demand_alloc_dir_hit_on_pf_brought + 1.U
  }
  // Demand hit on non-prefetched line (regular cache hit)
  when (alloc_is_demand && directory.io.result.valid && directory.io.result.bits.hit && !directory.io.result.bits.prefetched) {
    ctr_demand_alloc_dir_hit_regular := ctr_demand_alloc_dir_hit_regular + 1.U
  }

  // Eviction counters: detect when a Release (not ProbeAck) fires on the schedule
  // Release opcodes have bit 1 set (Release=6=0b110, ReleaseData=7=0b111)
  val evt_eviction = mshr_request.orR && schedule.c.valid && schedule.c.bits.opcode(1)
  val selected_meta_prefetched = Mux1H(mshr_selectOH, mshrs.map(_.io.status.bits.meta_prefetched))
  when (evt_eviction && schedule.c.bits.dirty) {
    ctr_evictions_dirty := ctr_evictions_dirty + 1.U
  }
  when (evt_eviction && !schedule.c.bits.dirty) {
    ctr_evictions_clean := ctr_evictions_clean + 1.U
  }
  when (evt_eviction && selected_meta_prefetched) {
    ctr_evictions_prefetched := ctr_evictions_prefetched + 1.U
  }

  // MSHR utilization: occupancy sum and full cycles (abc MSHRs only)
  val abc_mshr_valid = abc_mshrs.map(_.io.status.valid)
  ctr_mshr_occupancy_sum := ctr_mshr_occupancy_sum + PopCount(abc_mshr_valid)
  when (abc_mshr_valid.reduce(_ && _)) {
    ctr_mshr_full_cycles := ctr_mshr_full_cycles + 1.U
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
  val evt_prefetch_blocked = sinkA.io.req.valid && sinkA.io.req.bits.opcode === Hint && !sinkA.io.req.ready
  val evt_prefetch_miss    = alloc_is_hint && directory.io.result.valid && !directory.io.result.bits.hit
  val evt_prefetch_hit     = alloc_is_hint && directory.io.result.valid && directory.io.result.bits.hit
  val evt_demand_hit_pf    = alloc_is_demand && directory.io.result.valid && directory.io.result.bits.hit && directory.io.result.bits.prefetched
  val evt_demand_miss      = alloc_is_demand && directory.io.result.valid && !directory.io.result.bits.hit
  val evt_demand_hit_pf_useful = alloc_is_demand && directory.io.result.valid && directory.io.result.bits.hit && directory.io.result.bits.prefetch_brought
  val evt_late_prefetch    = request.valid && request.ready && queue && request.bits.prio(0) && request.bits.opcode =/= Hint && matched_mshr_is_hint

  PerfCounter(evt_prefetch_req,         "l2_pf_hint_req_accepted",       "L2 prefetch Hint requests accepted (SinkA)")
  PerfCounter(evt_prefetch_blocked,     "l2_pf_hint_req_blocked_cycles", "L2 prefetch Hint backpressure cycles (valid && !ready)")
  PerfCounter(evt_prefetch_miss,        "l2_pf_hint_alloc_dir_miss",     "L2 prefetch Hint alloc + directory miss (brings new line)")
  PerfCounter(evt_prefetch_hit,         "l2_pf_hint_alloc_dir_hit",      "L2 prefetch Hint alloc + directory hit (line already present)")
  PerfCounter(evt_demand_miss,          "l2_demand_alloc_dir_miss",      "L2 demand alloc + directory miss")
  PerfCounter(evt_demand_hit_pf,        "l2_demand_alloc_dir_hit_on_prefetched", "L2 demand alloc + directory hit on prefetched line")
  PerfCounter(evt_demand_hit_pf_useful, "l2_demand_alloc_dir_hit_on_pf_brought", "L2 demand alloc + directory hit on line prefetch brought")
  PerfCounter(evt_late_prefetch,        "l2_demand_queued_behind_prefetch",      "L2 demand queued behind in-flight prefetch (same-set MSHR)")

  // PerfCounter annotations for new counters
  val evt_demand_hit_regular_pc = alloc_is_demand && directory.io.result.valid && directory.io.result.bits.hit && !directory.io.result.bits.prefetched
  val evt_secondary_miss_pc = request.valid && request.ready && queue
  val evt_evict_dirty_pc = evt_eviction && schedule.c.bits.dirty
  val evt_evict_clean_pc = evt_eviction && !schedule.c.bits.dirty
  val evt_evict_prefetched_pc = evt_eviction && selected_meta_prefetched
  val evt_mshr_full_pc = abc_mshr_valid.reduce(_ && _)
  val evt_set_conflict_stall_pc = stall_abc.reduce(_ || _)

  PerfCounter(evt_demand_hit_regular_pc,   "l2_demand_alloc_dir_hit_regular",   "L2 demand alloc + directory hit on non-prefetched line")
  PerfCounter(evt_secondary_miss_pc,       "l2_secondary_misses",               "L2 request queued behind existing same-set MSHR")
  PerfCounter(evt_evict_dirty_pc,          "l2_evictions_dirty",                "L2 dirty evictions (writeback to memory)")
  PerfCounter(evt_evict_clean_pc,          "l2_evictions_clean",                "L2 clean evictions (silent drop)")
  PerfCounter(evt_evict_prefetched_pc,     "l2_evictions_prefetched",           "L2 evictions of lines with prefetched flag still set")
  // Note: mshr_occupancy_sum is an accumulator (not a boolean event), tracked only via register counter
  PerfCounter(evt_mshr_full_pc,            "l2_mshr_full_cycles",               "L2 cycles where all ABC MSHRs are occupied")
  PerfCounter(evt_set_conflict_stall_pc,   "l2_set_conflict_stall_cycles",      "L2 cycles where ABC MSHR stalled by BC/C set conflict")
  PerfCounter(evt_bank_conflict,           "l2_bank_conflict_cycles",           "L2 cycles where BankedStore port blocked by higher priority")

  // MSHR response meta-data fetch
  sinkC.io.way :=
    Mux(bc_mshr.io.status.valid && bc_mshr.io.status.bits.set === sinkC.io.set,
      bc_mshr.io.status.bits.way,
      Mux1H(abc_mshrs.map(m => m.io.status.valid && m.io.status.bits.set === sinkC.io.set),
            abc_mshrs.map(_.io.status.bits.way)))
  sinkD.io.way := VecInit(mshrs.map(_.io.status.bits.way))(sinkD.io.source)
  sinkD.io.set := VecInit(mshrs.map(_.io.status.bits.set))(sinkD.io.source)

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

  when (io.trigger) {
    printf(p"L2_PREFETCH_TRIG prefetch_req=${ctr_pf_hint_req_accepted} prefetch_miss=${ctr_pf_hint_alloc_dir_miss} prefetch_hit=${ctr_pf_hint_alloc_dir_hit} prefetch_blocked=${ctr_pf_hint_req_blocked_cycles} demand_hit_pf=${ctr_demand_alloc_dir_hit_on_prefetched} late_pf=${ctr_demand_queued_behind_prefetch} demand_miss=${ctr_demand_alloc_dir_miss} demand_hit_pf_useful=${ctr_demand_alloc_dir_hit_on_pf_brought}\n")
    printf(p"L2_CACHE_TRIG demand_hit_regular=${ctr_demand_alloc_dir_hit_regular} secondary_misses=${ctr_secondary_misses} evict_dirty=${ctr_evictions_dirty} evict_clean=${ctr_evictions_clean} evict_pf=${ctr_evictions_prefetched} mshr_occ_sum=${ctr_mshr_occupancy_sum} mshr_full=${ctr_mshr_full_cycles} set_conflict=${ctr_set_conflict_stall_cycles} bank_conflict=${ctr_bank_conflict_cycles}\n")
  }

  // Print prefetch counters at end of simulation via Verilog final block
  val finalPrint = Module(new PrefetchCounterFinalPrint)
  finalPrint.io.ctr_pf_hint_req_accepted       := ctr_pf_hint_req_accepted
  finalPrint.io.ctr_pf_hint_req_blocked_cycles := ctr_pf_hint_req_blocked_cycles
  finalPrint.io.ctr_pf_hint_alloc_dir_miss     := ctr_pf_hint_alloc_dir_miss
  finalPrint.io.ctr_pf_hint_alloc_dir_hit      := ctr_pf_hint_alloc_dir_hit
  finalPrint.io.ctr_demand_alloc_dir_miss              := ctr_demand_alloc_dir_miss
  finalPrint.io.ctr_demand_alloc_dir_hit_on_prefetched := ctr_demand_alloc_dir_hit_on_prefetched
  finalPrint.io.ctr_demand_alloc_dir_hit_on_pf_brought := ctr_demand_alloc_dir_hit_on_pf_brought
  finalPrint.io.ctr_demand_queued_behind_prefetch      := ctr_demand_queued_behind_prefetch
  finalPrint.io.ctr_demand_alloc_dir_hit_regular       := ctr_demand_alloc_dir_hit_regular
  finalPrint.io.ctr_secondary_misses                   := ctr_secondary_misses
  finalPrint.io.ctr_evictions_dirty                    := ctr_evictions_dirty
  finalPrint.io.ctr_evictions_clean                    := ctr_evictions_clean
  finalPrint.io.ctr_evictions_prefetched               := ctr_evictions_prefetched
  finalPrint.io.ctr_mshr_occupancy_sum                 := ctr_mshr_occupancy_sum
  finalPrint.io.ctr_mshr_full_cycles                   := ctr_mshr_full_cycles
  finalPrint.io.ctr_set_conflict_stall_cycles          := ctr_set_conflict_stall_cycles
  finalPrint.io.ctr_bank_conflict_cycles               := ctr_bank_conflict_cycles
  finalPrint.io.ctr_demand_miss_pending                := ctr_demand_miss_pending

  // Wire L2 counter output Vec for TMA integration
  // Order must match InclusiveCacheParameters.L2_NUM_COUNTERS and tma_counters.h
  io.l2Counters := VecInit(Seq(
    ctr_pf_hint_req_accepted,              //  0: l2_pf_hint_req_accepted
    ctr_pf_hint_req_blocked_cycles,        //  1: l2_pf_hint_req_blocked_cycles
    ctr_pf_hint_alloc_dir_miss,            //  2: l2_pf_hint_alloc_dir_miss
    ctr_pf_hint_alloc_dir_hit,             //  3: l2_pf_hint_alloc_dir_hit
    ctr_demand_alloc_dir_miss,             //  4: l2_demand_alloc_dir_miss
    ctr_demand_alloc_dir_hit_on_prefetched,//  5: l2_demand_alloc_dir_hit_on_prefetched
    ctr_demand_alloc_dir_hit_on_pf_brought,//  6: l2_demand_alloc_dir_hit_on_pf_brought
    ctr_demand_queued_behind_prefetch,     //  7: l2_demand_queued_behind_prefetch
    ctr_demand_alloc_dir_hit_regular,      //  8: l2_demand_alloc_dir_hit_regular
    ctr_secondary_misses,                  //  9: l2_secondary_misses
    ctr_evictions_dirty,                   // 10: l2_evictions_dirty
    ctr_evictions_clean,                   // 11: l2_evictions_clean
    ctr_evictions_prefetched,              // 12: l2_evictions_prefetched
    ctr_mshr_occupancy_sum,                // 13: l2_mshr_occupancy_sum
    ctr_mshr_full_cycles,                  // 14: l2_mshr_full_cycles
    ctr_set_conflict_stall_cycles,         // 15: l2_set_conflict_stall_cycles
    ctr_bank_conflict_cycles,              // 16: l2_bank_conflict_cycles
    ctr_demand_miss_pending                // 17: l2_demand_miss_pending
  ))

  def json: String = s"""{"addresses":[${addresses}],${simple},"directory":${directory.json},"subbanks":${bankedStore.json}}"""
}
