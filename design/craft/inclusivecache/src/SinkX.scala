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
import freechips.rocketchip.tilelink.{TLHints, TLMessages}

class SinkXRequest(params: InclusiveCacheParameters) extends InclusiveCacheBundle(params)
{
  val address = UInt(params.inner.bundle.addressBits.W)
  val invalidate = Bool()
}

class SinkX(params: InclusiveCacheParameters) extends Module
{
  val io = IO(new Bundle {
    val req = Decoupled(new FullRequest(params))
    val x = Flipped(Decoupled(new SinkXRequest(params)))
    // L2PageAhead: this bank's internal prefetches (line addresses from the engine) and the scheduler's registered
    // admission (pfAllowed)
    val pf        = if (params.micro.pageAhead.isDefined) Some(Flipped(Decoupled(UInt(params.inner.bundle.addressBits.W)))) else None
    val pfAllowed = if (params.micro.pageAhead.isDefined) Some(Input(Bool())) else None
  })

  val x = Queue(io.x, 1)
  // L2PageAhead: a prefetch waits in its own registered 1-entry queue, so a flush command never queues behind one; it
  // is presented only when no flush command is pending (flushes keep their priority) and pfAllowed is set, and it is
  // dequeued only when the scheduler takes it. Without the engine pq is None and this is the parent's SinkX.
  val pq = io.pf.map(Queue(_, 1))
  val pfGo = pq.map(q => q.valid && io.pfAllowed.get && !x.valid).getOrElse(false.B)
  val (tag, set, offset) = params.parseAddress(pq.map(q => Mux(x.valid, x.bits.address, q.bits)).getOrElse(x.bits.address))

  x.ready := io.req.ready
  io.req.valid := (if (pq.isDefined) x.valid || pfGo else x.valid)
  pq.foreach { q => q.ready := io.req.ready && pfGo }
  params.ccover(x.valid && !x.ready, "SINKX_STALL", "Backpressure when accepting a control message")

  // The source does not matter, because a flush command never allocates a way.
  // However, it must be a legal source, otherwise assertions might spuriously fire.
  val flushSource = params.inner.client.clients.map(_.sourceId.start).min
  // L2PageAhead: a prefetch is never answered; it carries the lowest id of the probed (L1D) client, or the flush id
  val pfSource = params.inner.client.clients.filter(_.supports.probe).map(_.sourceId.start)
    .reduceOption(_ min _).getOrElse(flushSource)

  io.req.bits.prio               := VecInit(1.U(3.W).asBools) // same prio as A
  io.req.bits.control.flush      := (if (pq.isDefined) x.valid else true.B)
  io.req.bits.control.invalidate := (if (pq.isDefined) x.valid && x.bits.invalidate else x.bits.invalidate)
  io.req.bits.control.prefetch.foreach(_ := !x.valid) // L2PageAhead: valid only with pfGo
  io.req.bits.opcode             := (if (pq.isDefined) Mux(x.valid, 0.U(3.W), TLMessages.Hint) else 0.U)
  io.req.bits.param              := (if (pq.isDefined) Mux(x.valid, 0.U(3.W), TLHints.PREFETCH_READ) else 0.U)
  io.req.bits.size               := params.offsetBits.U
  io.req.bits.source             := (if (pq.isDefined) Mux(x.valid, flushSource.U, pfSource.U) else flushSource.U)
  io.req.bits.offset             := 0.U
  io.req.bits.set                := set
  io.req.bits.tag                := tag
  io.req.bits.put                := 0.U
}
