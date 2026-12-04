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
import freechips.rocketchip.util._

// headCache (timing): keep a register copy of every queue's head entry. The peek port io.data is then one read indexed
// by io.pop.bits instead of the two chained reads data(head(io.pop.bits)); the copy follows the head pointer (written
// by a push into an empty queue and by every pop). Same io behavior; costs queues x gen bits of flops.
case class ListBufferParameters[T <: Data](gen: T, queues: Int, entries: Int, bypass: Boolean, headCache: Boolean = false,
                                           fastPop: Boolean = false)
{
  require (!(bypass && headCache), "ListBuffer: headCache is built without the push->peek bypass")
  require (!fastPop || headCache, "ListBuffer: fastPop is a headCache variant (ListBufferFastPop)")
  val queueBits = log2Up(queues)
  val entryBits = log2Up(entries)
}

class ListBufferPush[T <: Data](params: ListBufferParameters[T]) extends Bundle
{
  val index = UInt(params.queueBits.W)
  val data  = Output(params.gen)
}

class ListBufferIO[T <: Data](params: ListBufferParameters[T]) extends Bundle
{
  // push is visible on the same cycle; flow queues
  val push  = Flipped(Decoupled(new ListBufferPush(params)))
  val valid = Output(UInt(params.queues.W))
  val pop   = Flipped(Valid(UInt(params.queueBits.W)))
  val data  = Output(params.gen)
  // fastPop: one-hot copies of push.bits.index and pop.bits (pop's may be zero when nothing pops), every queue's head
  val pushOH = if (params.fastPop) Some(Input(UInt(params.queues.W))) else None
  val popOH  = if (params.fastPop) Some(Input(UInt(params.queues.W))) else None
  val heads  = if (params.fastPop) Some(Output(Vec(params.queues, params.gen))) else None
}

abstract class ListBufferModule[T <: Data](params: ListBufferParameters[T]) extends Module
{
  val io = IO(new ListBufferIO(params))
}

class ListBuffer[T <: Data](params: ListBufferParameters[T]) extends ListBufferModule[T](params)
{
  override def desiredName = s"ListBuffer_${params.gen.typeName}_q${params.queues}_e${params.entries}"
  require (!params.fastPop, "ListBuffer: fastPop is built by ListBufferFastPop")

  val valid = RegInit(0.U(params.queues.W))
  val head  = Mem(params.queues, UInt(params.entryBits.W))
  val tail  = Mem(params.queues, UInt(params.entryBits.W))
  val used  = RegInit(0.U(params.entries.W))
  val next  = Mem(params.entries, UInt(params.entryBits.W))
  val data  = Mem(params.entries, params.gen)

  val freeOH = ~(leftOR(~used) << 1) & ~used
  val freeIdx = OHToUInt(freeOH)

  val valid_set = WireDefault(0.U(params.queues.W))
  val valid_clr = WireDefault(0.U(params.queues.W))
  val used_set  = WireDefault(0.U(params.entries.W))
  val used_clr  = WireDefault(0.U(params.entries.W))

  val push_tail = tail.read(io.push.bits.index)
  val push_valid = valid(io.push.bits.index)

  // headCache: headData(q) == data(head(q)) for every valid queue q
  val headData = if (params.headCache) Some(Reg(Vec(params.queues, params.gen))) else None

  io.push.ready := !used.andR
  when (io.push.fire) {
    valid_set := UIntToOH(io.push.bits.index, params.queues)
    used_set := freeOH
    data.write(freeIdx, io.push.bits.data)
    when (push_valid) {
      next.write(push_tail, freeIdx)
    } .otherwise {
      head.write(io.push.bits.index, freeIdx)
      headData.foreach { hd => hd(io.push.bits.index) := io.push.bits.data } // the pushed entry is the new head
    }
    tail.write(io.push.bits.index, freeIdx)
  }

  val pop_head = head.read(io.pop.bits)
  val pop_valid = valid(io.pop.bits)

  // Bypass push data to the peek port
  io.data := (if (params.headCache) headData.get(io.pop.bits)
              else if (!params.bypass) data.read(pop_head) else Mux(!pop_valid, io.push.bits.data, data.read(pop_head)))
  io.valid := (if (!params.bypass) valid else (valid | valid_set))

  // It is an error to pop something that is not valid
  assert (!io.pop.fire || (io.valid)(io.pop.bits))

  when (io.pop.fire) {
    used_clr := UIntToOH(pop_head, params.entries)
    when (pop_head === tail.read(io.pop.bits)) {
      valid_clr := UIntToOH(io.pop.bits, params.queues)
    }
    val pop_next_is_push = io.push.fire && push_valid && push_tail === pop_head // this cycle's push follows the popped head
    head.write(io.pop.bits, Mux(pop_next_is_push, freeIdx, next.read(pop_head)))
    // headCache: the new head's data (garbage when the queue empties: valid(q) clears and the next push rewrites it)
    headData.foreach { hd =>
      hd(io.pop.bits) := Mux(pop_next_is_push, io.push.bits.data, data.read(next.read(pop_head)))
    }
  }

  // Empty bypass changes no state
  when ((!params.bypass).B || !io.pop.valid || pop_valid) {
    used  := (used  & ~used_clr)  | used_set
    valid := (valid & ~valid_clr) | valid_set
  }
}

// fastPop (timing, the L2 scheduler's request buffer; needs headCache): built for one pop and one push per cycle with
// one-hot queue selects (io.popOH / io.pushOH, the caller's one-hot copies of pop.bits / push.bits.index).
//  - nextData(e) is a copy of the entry that follows entry e, written when a push links behind e. A pop's new head entry
//    is then nextData(head(q)) -- one read after the head read -- instead of headCache's data(next(head(q))); the copies
//    and headData hold every entry, so there is no data array.
//  - head / tail are read through the one-hot selects (no encoded-index decode), and whether a pop empties its queue
//    comes from registers (head === tail). A push into the queue this cycle's pop empties is a push into an empty queue,
//    so the head write needs no push-tail / pop-head compare.
//  - io.heads exposes every queue's head entry, so the caller can preselect each consumer's next entry ahead of its own
//    arbiter.
// io behaves as ListBuffer with headCache: io.data is the popped queue's head (zero when popOH is zero).
class ListBufferFastPop[T <: Data](params: ListBufferParameters[T]) extends ListBufferModule[T](params)
{
  override def desiredName = s"ListBufferFastPop_${params.gen.typeName}_q${params.queues}_e${params.entries}"
  require (params.fastPop && !params.bypass)

  val valid    = RegInit(0.U(params.queues.W))
  val used     = RegInit(0.U(params.entries.W))
  val head     = Reg(Vec(params.queues,  UInt(params.entryBits.W)))
  val tail     = Reg(Vec(params.queues,  UInt(params.entryBits.W)))
  val next     = Reg(Vec(params.entries, UInt(params.entryBits.W)))
  val headData = Reg(Vec(params.queues,  params.gen)) // headData(q) == the data of head(q) for every valid queue q
  val nextData = Reg(Vec(params.entries, params.gen)) // nextData(e) == the data of next(e) whenever e has a successor

  val pushOH = io.pushOH.get
  val popOH  = io.popOH.get

  val freeOH  = ~(leftOR(~used) << 1) & ~used
  val freeIdx = OHToUInt(freeOH)

  // Pop: the popped queue's head entry; the queues this pop empties (one entry left) come from registers
  val one_entry   = VecInit((head zip tail).map { case (h, t) => h === t }).asUInt
  val pop_head    = Mux1H(popOH, head)
  val pop_empties = Mux(io.pop.valid, popOH & one_entry, 0.U)
  // Push: links behind the tail of a queue that stays non-empty; a queue the pop empties takes it as its new head
  val live        = valid & ~pop_empties
  val push_live   = (pushOH & live).orR
  val push_tail   = Mux1H(pushOH, tail)

  io.push.ready := !used.andR
  io.valid      := valid
  io.data       := Mux1H(popOH, headData)
  io.heads.get  := headData

  val used_clr  = Mux(io.pop.valid, UIntToOH(pop_head, params.entries), 0.U)
  val used_set  = Mux(io.push.fire, freeOH, 0.U)
  val valid_set = Mux(io.push.fire, pushOH, 0.U)
  used  := (used  & ~used_clr)    | used_set
  valid := (valid & ~pop_empties) | valid_set

  // The popped queue's new head (garbage when the pop empties it: valid(q) clears, or the push below rewrites it)
  val pop_next     = next(pop_head)
  val pop_nextData = nextData(pop_head)
  for (q <- 0 until params.queues) {
    when (io.pop.valid && popOH(q)) {
      head(q)     := pop_next
      headData(q) := pop_nextData
    }
    when (io.push.fire && pushOH(q)) {
      tail(q) := freeIdx
      when (!live(q)) { // the pushed entry is the new head (last connect: wins over the pop above)
        head(q)     := freeIdx
        headData(q) := io.push.bits.data
      }
    }
  }
  when (io.push.fire && push_live) {
    next(push_tail)     := freeIdx
    nextData(push_tail) := io.push.bits.data
  }

  // It is an error to pop something that is not valid; the one-hot selects must match the encoded indices
  assert (!io.pop.valid || (valid & popOH).orR)
  assert (PopCount(popOH) <= 1.U && PopCount(pushOH) <= 1.U)
  assert (!io.pop.valid || popOH === UIntToOH(io.pop.bits, params.queues))
  assert (!io.push.valid || pushOH === UIntToOH(io.push.bits.index, params.queues))
}
