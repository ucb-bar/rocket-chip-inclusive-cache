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

package freechips.rocketchip.subsystem

import chisel3._
import org.chipsalliance.cde.config._
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.tile._
import freechips.rocketchip.rocket._
import freechips.rocketchip.tilelink._
import sifive.blocks.inclusivecache._
import freechips.rocketchip.devices.tilelink._
import freechips.rocketchip.prci.{ClockCrossingType, NoCrossing}
import freechips.rocketchip.util._
import sifive.blocks.inclusivecache.InclusiveCacheParameters

case class InclusiveCacheParams(
  ways: Int,
  sets: Int,
  writeBytes: Int, // backing store update granularity
  portFactor: Int, // numSubBanks = (widest TL port * portFactor) / writeBytes
  memCycles: Int,  // # of L2 clock cycles for a memory round-trip (50ns @ 800MHz)
  physicalFilter: Option[PhysicalFilterParams] = None,
  hintsSkipProbe: Boolean = false, // do hints probe the same client
  bankedControl: Boolean = false, // bank the cache ctrl with the cache banks
  ctrlAddr: Option[BigInt] = Some(InclusiveCacheParameters.L2ControlAddress),
  ctrlXType: ClockCrossingType = NoCrossing, // crossing between cbus and the L2's (sbus-clocked) control ports
  // Interior/Exterior refer to placement either inside the Scheduler or outside it
  // Inner/Outer refer to buffers on the front (towards cores) or back (towards DDR) of the L2
  bufInnerInterior: InclusiveCachePortParameters = InclusiveCachePortParameters.fullC,
  bufInnerExterior: InclusiveCachePortParameters = InclusiveCachePortParameters.flowAD,
  bufOuterInterior: InclusiveCachePortParameters = InclusiveCachePortParameters.full,
  bufOuterExterior: InclusiveCachePortParameters = InclusiveCachePortParameters.none,
  earlyAcquire: Option[L2EarlyAcquireParams] = None,
  requestHeadCache: Boolean = false, // timing: per-queue head copy in the scheduler's request ListBuffer
  requestFastPop: Boolean = false,   // timing: one-hot request ListBuffer pops, preselected MSHR refills, no bypass
  rrip: Option[L2RripParams] = None, // L2HintDuelRRIP: SRRIP replacement, set-dueled Hint insertion
  fastHit: Boolean = false,           // L2ResponseBypass: clean-hit D from the directory-result cycle
  fillForward: Boolean = false,       // L2ResponseBypass: refill beats forwarded to the inner D
  pageAhead: Option[L2PageAheadParams] = None, // L2PageAhead: L2-internal page-bounded tagged next-N-line prefetcher
  schedSelCopy: Boolean = false,      // timing: per-consumer copies of the scheduler's MSHR grant; FastHit check per way
  sourceCReg: Boolean = false)        // timing: SourceC's first dirty-victim read from its request register (+1 cycle)

case object InclusiveCacheKey extends Field[InclusiveCacheParams]

class WithInclusiveCache(
  nWays: Int = 8,
  capacityKB: Int = 512,
  outerLatencyCycles: Int = 40,
  subBankingFactor: Int = 4,
  hintsSkipProbe: Boolean = false,
  bankedControl: Boolean = false,
  ctrlAddr: Option[BigInt] = Some(InclusiveCacheParameters.L2ControlAddress),
  ctrlXType: ClockCrossingType = NoCrossing,
  writeBytes: Int = 8
) extends Config((site, here, up) => {
  case InclusiveCacheKey => InclusiveCacheParams(
      sets = (capacityKB * 1024)/(site(CacheBlockBytes) * nWays * up(SubsystemBankedCoherenceKey, site).nBanks),
      ways = nWays,
      memCycles = outerLatencyCycles,
      writeBytes = writeBytes,
      portFactor = subBankingFactor,
      hintsSkipProbe = hintsSkipProbe,
      bankedControl = bankedControl,
      ctrlAddr = ctrlAddr,
      ctrlXType = ctrlXType)
  case SubsystemBankedCoherenceKey => up(SubsystemBankedCoherenceKey, site).copy(coherenceManager = { context =>
    implicit val p = context.p
    val sbus = context.tlBusWrapperLocationMap(SBUS)
    val cbus = context.tlBusWrapperLocationMap.lift(CBUS).getOrElse(sbus)
    // InclusiveCacheParams has more than 22 fields, beyond what a Scala 2 case-class extractor can match
    val icp = p(InclusiveCacheKey)
    val ways = icp.ways
    val sets = icp.sets
    val writeBytes = icp.writeBytes
    val portFactor = icp.portFactor
    val memCycles = icp.memCycles
    val physicalFilter = icp.physicalFilter
    val hintsSkipProbe = icp.hintsSkipProbe
    val bankedControl = icp.bankedControl
    val ctrlAddr = icp.ctrlAddr
    val ctrlXType = icp.ctrlXType
    val bufInnerInterior = icp.bufInnerInterior
    val bufInnerExterior = icp.bufInnerExterior
    val bufOuterInterior = icp.bufOuterInterior
    val bufOuterExterior = icp.bufOuterExterior
    val earlyAcquire = icp.earlyAcquire
    val requestHeadCache = icp.requestHeadCache
    val requestFastPop = icp.requestFastPop
    val rrip = icp.rrip
    val fastHit = icp.fastHit
    val fillForward = icp.fillForward
    val pageAhead = icp.pageAhead
    val schedSelCopy = icp.schedSelCopy
    val sourceCReg = icp.sourceCReg

    val l2Ctrl = ctrlAddr.map { addr =>
      InclusiveCacheControlParameters(
        address = addr,
        beatBytes = cbus.beatBytes,
        bankedControl = bankedControl)
    }
    val l2 = LazyModule(new InclusiveCache(
      CacheParameters(
        level = 2,
        ways = ways,
        sets = sets,
        blockBytes = sbus.blockBytes,
        beatBytes = sbus.beatBytes,
        hintsSkipProbe = hintsSkipProbe),
      InclusiveCacheMicroParameters(
        writeBytes = writeBytes,
        portFactor = portFactor,
        memCycles = memCycles,
        innerBuf = bufInnerInterior,
        outerBuf = bufOuterInterior,
        earlyAcquire = earlyAcquire,
        requestHeadCache = requestHeadCache,
        requestFastPop = requestFastPop,
        rrip = rrip,
        fastHit = fastHit,
        fillForward = fillForward,
        pageAhead = pageAhead,
        schedSelCopy = schedSelCopy,
        sourceCReg = sourceCReg),
      l2Ctrl))

    // Expose L2 performance counters at the CoherenceManagerWrapper level
    // via InModuleBody so they're accessible from ChipyardSubsystemModuleImp
    val l2CountersAtWrapper = InModuleBody {
      val counters = IO(Output(Vec(InclusiveCacheParameters.L2_NUM_COUNTERS, UInt(64.W))))
      counters.suggestName("l2_perf_counters")
      counters := l2.module.l2PerfCounters
      counters
    }
    InclusiveCachePerfCounterRef.setCounters(l2CountersAtWrapper)

    def skipMMIO(x: TLClientParameters) = {
      val dcacheMMIO =
        x.requestFifo &&
        x.sourceId.start % 2 == 1 && // 1 => dcache issues acquires from another master
        x.nodePath.last.name == "dcache.node"
      if (dcacheMMIO) None else Some(x)
    }

    val filter = LazyModule(new TLFilter(cfilter = skipMMIO))
    val l2_inner_buffer = bufInnerExterior()
    val l2_outer_buffer = bufOuterExterior()
    val cork = LazyModule(new TLCacheCork)
    val lastLevelNode = cork.node

    l2_inner_buffer.suggestName("InclusiveCache_inner_TLBuffer")
    l2_outer_buffer.suggestName("InclusiveCache_outer_TLBuffer")

    l2_inner_buffer.node :*= filter.node
    l2.node :*= l2_inner_buffer.node
    l2_outer_buffer.node :*= l2.node

    /* PhysicalFilters need to be on the TL-C side of a CacheCork to prevent Acquire.NtoB -> Grant.toT */
    physicalFilter match {
      case None => lastLevelNode :*= l2_outer_buffer.node
      case Some(fp) => {
        val physicalFilter = LazyModule(new PhysicalFilter(fp.copy(controlBeatBytes = cbus.beatBytes)))
        lastLevelNode :*= physicalFilter.node :*= l2_outer_buffer.node
        physicalFilter.controlNode := LazyScope("physical_filter_xing", "TLPhysicalFilterCtrlCrossing") {
          TLBuffer(1) := TLFragmenter(cbus, Some("LLCPhysicalFilter")) := cbus.crossOutHelper(ctrlXType)
        }
      }
    }

    l2.ctrls.foreach {
      _.ctrlnode := LazyScope("l2_ctrl_xing", "TLL2CtrlCrossing") {
        TLBuffer(1) := TLFragmenter(cbus, Some("LLCCtrl")) := cbus.crossOutHelper(ctrlXType)
      }
    }

    ElaborationArtefacts.add("l2.json", l2.module.json)
    (filter.node, lastLevelNode, None)
  })
})
