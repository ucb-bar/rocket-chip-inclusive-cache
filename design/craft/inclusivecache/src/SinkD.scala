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
import freechips.rocketchip.tilelink._

class SinkDResponse(params: InclusiveCacheParameters) extends InclusiveCacheBundle(params)
{
  val last   = Bool()
  val opcode = UInt(3.W)
  val param  = UInt(3.W)
  val source = UInt(params.outer.bundle.sourceBits.W)
  val sink   = UInt(params.outer.bundle.sinkBits.W)
  val denied = Bool()
}

// Only response metadata is duplicated here; line data lives in the separate beat array.
class SinkDHoldMeta(params: InclusiveCacheParameters) extends InclusiveCacheBundle(params)
{
  val resp = new SinkDResponse(params)
  val hasData = Bool()
  val set = UInt(params.setBits.W)
  val way = UInt(params.wayBits.W)
}

class SinkD(params: InclusiveCacheParameters) extends Module
{
  val io = IO(new Bundle {
    val resp = Valid(new SinkDResponse(params)) // Grant or ReleaseAck
    val d = Flipped(Decoupled(new TLBundleD(params.outer.bundle)))
    // Lookup the set+way from MSHRs
    val source = UInt(params.outer.bundle.sourceBits.W)
    val way    = Flipped(UInt(params.wayBits.W))
    val set    = Flipped(UInt(params.setBits.W))
    // Early-Acquire protection for the incoming source and the reserved slots.
    val hold_needed = Input(Bool())
    val hold_slot = Input(UInt(params.holdSlotBits.W))
    val hold_reserved = Input(Vec(params.holdSlots, Bool()))
    val hold_owner = Input(Vec(params.holdSlots, UInt(log2Ceil(params.mshrs).W)))
    val slot_hold_needed = Input(Vec(params.holdSlots, Bool()))
    val hold_busy = Output(Vec(params.holdSlots, Bool()))
    // Banked Store port
    val bs_adr = Decoupled(new BankedStoreOuterAddress(params))
    val bs_dat = new BankedStoreOuterPoison(params)
    // WaR hazard
    val grant_req = new SourceDHazard(params)
    val grant_safe = Flipped(Bool())
    // L2ResponseBypass (FillForward): the refill's inner response, forwarded beat by beat (one-beat register), and what
    // the MSHR of io.source offers for it
    val fwd        = Decoupled(new TLBundleD(params.inner.bundle))
    val fwd_ok     = Input(Bool())
    val fwd_opcode = Input(UInt(3.W))
    val fwd_param  = Input(UInt(3.W))
    val fwd_size   = Input(UInt(params.inner.bundle.sizeBits.W))
    val fwd_source = Input(UInt(params.inner.bundle.sourceBits.W))
    val fwd_taken  = Output(Bool())
  })

  // No restrictions on buffer
  val d = params.micro.outerBuf.d(io.d)

  val (first, last, _, beat) = params.outer.count(d)
  val hasData = params.outer.hasData(d.bits)

  io.source := Mux(d.valid, d.bits.source, RegEnable(d.bits.source, d.valid))
  io.grant_req.way := io.way
  io.grant_req.set := io.set

  val parking_active = WireDefault(false.B)
  val replay_active = WireDefault(false.B)

  // Also send Grant(NoData) to BS to ensure correct data ordering
  io.resp.valid := (first || last) && d.fire
  d.ready := io.bs_adr.ready && (!first || io.grant_safe)
  io.bs_adr.valid := !first || (d.valid && io.grant_safe)
  params.ccover(d.valid && first && !parking_active && !replay_active && !io.grant_safe, "SINKD_HAZARD", "Prevented Grant data hazard with backpressure")
  params.ccover(io.bs_adr.valid && !io.bs_adr.ready, "SINKD_SRAM_STALL", "Data SRAM busy")

  io.resp.bits.last   := last
  io.resp.bits.opcode := d.bits.opcode
  io.resp.bits.param  := d.bits.param
  io.resp.bits.source := d.bits.source
  io.resp.bits.sink   := d.bits.sink
  io.resp.bits.denied := d.bits.denied

  io.bs_adr.bits.noop := !d.valid || !hasData
  io.bs_adr.bits.way  := io.way
  io.bs_adr.bits.set  := io.set
  io.bs_adr.bits.beat := Mux(d.valid, beat, RegEnable(beat + io.bs_adr.ready.asUInt, d.valid))
  io.bs_adr.bits.mask := ~0.U(params.outerMaskBits.W)
  io.bs_dat.data      := d.bits.data

  // L2ResponseBypass (FillForward): a GrantData refill whose MSHR offers it (fwd_ok: a plain full-block A miss whose D
  // is still to be sent), that L2EarlyAcquire8 does not park (hold_needed) or replay, and that finds the forward
  // register free at its first beat, is forwarded: every beat is still written to the BankedStore and reported to the
  // MSHR as before, and is also copied into a one-beat register that drives the inner D the next cycle (ahead of
  // SourceD); the MSHR marks its D sent (fwd_taken), so SourceD never reads the line back. Mid-message the outer D
  // waits for the register. Placed before the hold block, whose replay / parking overrides win.
  io.fwd.valid  := false.B
  io.fwd.bits   := DontCare
  io.fwd_taken  := false.B
  if (params.micro.fillForward) {
    val fwdBeat  = Reg(new TLBundleD(params.inner.bundle))
    val fwdValid = RegInit(false.B)
    val fwding   = RegInit(false.B)                       // inside a forwarded message, after its first beat
    val canTake  = !fwdValid || io.fwd.ready
    val outerT   = d.bits.param === TLPermissions.toT
    val start    = first && d.valid && d.bits.opcode === TLMessages.GrantData && !d.bits.denied &&
                   io.fwd_ok && !io.hold_needed && !replay_active && canTake
    val take     = Mux(first, start, fwding)
    when (!first && fwding) { d.ready := io.bs_adr.ready && canTake }   // back-pressure only mid-message
    when (!first && fwding && !canTake) { io.bs_adr.bits.noop := true.B }
    // BUG3-FIX: a forwarded message stalled mid-message on the forward register (io.fwd.ready low: the inner-D
    // TLArbiter is locked on a SourceD multi-beat message) must not keep its BankedStore reservation. SourceD needs
    // that bank to read its message's next beat (sinkD > sourceDr), so the noop hold above deadlocked the bank, and
    // through the sbus D crossbar locked on this bank, every bank ("Pipeline has hung" in mcf/gcc/omnetpp ref).
    // After one stalled cycle (registered, so no new combinational path) drop the reservation and stop accepting outer
    // beats until the forward register drains; the next beat re-arbitrates for the bank as usual.
    val fwdStall = RegNext(fwdValid && !io.fwd.ready, false.B)
    when (!first && fwding && fwdStall) {
      io.bs_adr.valid := false.B
      d.ready         := false.B
    }
    io.fwd_taken := d.fire && start
    when (io.fwd.fire) { fwdValid := false.B }
    when (d.fire && take) {
      fwdValid        := true.B
      fwdBeat.data    := d.bits.data
      fwdBeat.denied  := false.B
      fwdBeat.corrupt := false.B
      when (first) {
        fwdBeat.opcode := io.fwd_opcode
        fwdBeat.param  := Mux(io.fwd_opcode === TLMessages.GrantData,
                            Mux(io.fwd_param === TLPermissions.NtoB && !outerT, TLPermissions.toB, TLPermissions.toT), 0.U)
        fwdBeat.size   := io.fwd_size
        fwdBeat.source := io.fwd_source
        fwdBeat.sink   := d.bits.source // the MSHR index (the inner GrantAck's sink)
      }
    }
    when (d.fire && first) { fwding := start && !last } .elsewhen (d.fire && last) { fwding := false.B }
    io.fwd.valid := fwdValid
    io.fwd.bits  := fwdBeat
  }

  if (params.holdSlots > 0) {
    val beats = params.cache.blockBytes / params.outer.manager.beatBytes
    val full = RegInit(VecInit(Seq.fill(params.holdSlots)(false.B)))
    val meta = Reg(Vec(params.holdSlots, new SinkDHoldMeta(params)))
    val data = Reg(Vec(params.holdSlots, Vec(beats, UInt(params.outer.bundle.dataBits.W))))
    val park_active = RegInit(false.B)
    val park_slot = Reg(UInt(params.holdSlotBits.W))
    val drain_active = RegInit(false.B)
    val drain_slot = Reg(UInt(params.holdSlotBits.W))
    val drain_beat = RegInit(0.U(params.outerBeatBits.W))

    val ready_slots = VecInit((0 until params.holdSlots).map(i => full(i) && !io.slot_hold_needed(i)))
    // Replay has priority only at an incoming message boundary; latch it through the last beat.
    val replay = drain_active || (first && ready_slots.asUInt.orR)
    val replay_slot = Mux(drain_active, drain_slot, PriorityEncoder(ready_slots.asUInt))
    val replay_beat = Mux(drain_active, drain_beat, 0.U)
    val replay_meta = meta(replay_slot)
    val replay_first = replay_beat === 0.U
    val replay_last = !replay_meta.hasData || replay_beat === (beats - 1).U

    val is_grant = d.bits.opcode === TLMessages.Grant || d.bits.opcode === TLMessages.GrantData
    // A first-beat decision survives a mid-message change in the victim's protection state.
    val parking = !replay && Mux(first, is_grant && io.hold_needed, park_active)
    val incoming_slot = Mux(first, io.hold_slot, park_slot)
    parking_active := parking
    replay_active := replay

    for (i <- 0 until params.holdSlots) {
      io.hold_busy(i) := full(i) || (park_active && park_slot === i.U) ||
        (replay && replay_slot === i.U) || (parking && d.valid && incoming_slot === i.U)
      when (full(i)) {
        assert(io.hold_reserved(i), "A parked Grant must retain its reservation")
      }
    }

    when (replay) {
      // Route response and hazard checks by stored metadata, never the live outer-D source.
      d.ready := false.B
      io.grant_req.way := replay_meta.way
      io.grant_req.set := replay_meta.set
      io.bs_adr.valid := !replay_first || io.grant_safe
      io.bs_adr.bits.noop := !replay_meta.hasData
      io.bs_adr.bits.way := replay_meta.way
      io.bs_adr.bits.set := replay_meta.set
      io.bs_adr.bits.beat := replay_beat
      io.bs_dat.data := data(replay_slot)(replay_beat)
      io.resp.valid := io.bs_adr.fire && (replay_first || replay_last)
      io.resp.bits := replay_meta.resp
      io.resp.bits.last := replay_last

      assert(full(replay_slot) && !io.slot_hold_needed(replay_slot),
        "Only a complete Grant with a safe victim can replay")
      when (!drain_active) {
        drain_active := true.B
        drain_slot := replay_slot
        drain_beat := 0.U
      }
      when (io.bs_adr.fire) {
        when (replay_last) {
          full(replay_slot) := false.B
          drain_active := false.B
          drain_beat := 0.U
        } .otherwise {
          drain_beat := replay_beat + 1.U
        }
      }
    } .elsewhen (parking) {
      // Do not wait for BankedStore/grant_safe, and do not notify the MSHR yet.
      // ReleaseAcks never enter this branch: they can unblock dirty-victim eviction.
      d.ready := true.B
      io.bs_adr.valid := false.B
      io.resp.valid := false.B
      when (d.fire) {
        assert(incoming_slot < params.holdSlots.U)
        assert(is_grant, "Only Grants can be parked")
        assert(io.hold_reserved(incoming_slot) &&
          io.hold_owner(incoming_slot) === d.bits.source,
          "Incoming Grant must belong to its reserved slot")
        assert(!full(incoming_slot), "A Grant cannot overwrite a full hold slot")
        when (first) {
          park_slot := incoming_slot
          meta(incoming_slot).resp.last := last
          meta(incoming_slot).resp.opcode := d.bits.opcode
          meta(incoming_slot).resp.param := d.bits.param
          meta(incoming_slot).resp.source := d.bits.source
          meta(incoming_slot).resp.sink := d.bits.sink
          meta(incoming_slot).resp.denied := d.bits.denied
          meta(incoming_slot).hasData := hasData
          meta(incoming_slot).set := io.set
          meta(incoming_slot).way := io.way
        }
        when (hasData) { data(incoming_slot)(beat) := d.bits.data }
        park_active := !last
        when (last) { full(incoming_slot) := true.B }
      }
    }
  }

  assert (!(d.valid && d.bits.corrupt && !d.bits.denied), "Data poisoning unsupported")
}
