package vexiiriscv.soc.openfpgaos

import spinal.core._
import spinal.core.fiber.Fiber
import spinal.lib._
import spinal.lib.bus.amba4.axi.{Axi4, Axi4SpecRenamer}
import spinal.lib.bus.tilelink.fabric
import spinal.lib.bus.tilelink.fabric.{Axi4Bridge, Node}
import spinal.lib.misc.InterruptNode
import spinal.lib.system.tag.{PMA, PmaRegion, VirtualEndpoint}
import vexiiriscv.ParamSimple
import vexiiriscv.soc.TilelinkVexiiRiscvFiber

import scala.collection.mutable.ArrayBuffer

/**
 * openfpgaOS VexiiRiscv top.
 *
 * Topology (no coherency hub, I/D split — the three master buses hit the
 * downstream target-port router as independent masters so I-fetch,
 * D-load, and IO access can overlap across the 5 physical slaves):
 *
 *   L1 I$ (64 KB) ──────────────→ i_axi   (read-only)
 *   L1 D$ (64 KB) ──────────────→ d_axi   (cached load/store)
 *   LsuPlugin IO bus ───────────→ p_axi   (uncached LSU/IO bus)
 *
 * Three AXI4 masters out (all 32-bit):
 *   i_axi : instruction refills; AR/R only, AW/W/B tied off by Axi4Bridge
 *   d_axi : L1 D$ refills + writebacks + Zicbom cbo.* traffic
 *   p_axi : uncached LSU/IO, MMIO + uncached memory aliases
 *
 * The downstream Verilog (cpu_system.v) muxes all three masters onto
 * the five physical slaves (sdram, cram0, cram1, sram, local) by
 * address decode.  Because i_axi and d_axi have independent global-busy
 * tracking at the router, an I-fetch to SDRAM can overlap a D-load to
 * CRAM0 (or any distinct target pair).
 *
 * Coherency is disabled so Zicbom (cbo.clean/flush/inval) works: the
 * LsuL1Plugin enforces !withCoherency in its Cbm area.
 */
class OpenFpgaVexii(param: ParamSimple, regions: Seq[PmaRegion]) extends Component {
  val plugins = param.plugins()
  val cpu = new TilelinkVexiiRiscvFiber(plugins)

  // Three independent AXI4 bridges — one per CPU master bus.  iBus is
  // read-only (no PUT support → no mask field on A), so use the local
  // read-only bridge; the stock Axi4Bridge null-derefs on such upstreams.
  val iBridge = new Axi4ReadOnlyBridge()
  iBridge.up.forceDataWidth(32)
  iBridge.up << cpu.iBus

  val dBridge = new Axi4Bridge()
  dBridge.up.forceDataWidth(32)
  dBridge.up << cpu.lsuL1Bus

  val ioBridge = new Axi4Bridge()
  ioBridge.up.forceDataWidth(32)
  ioBridge.up << cpu.dBus

  val mainRegions = regions.filter(_.isMain)
  val ioRegions   = regions.filterNot(_.isMain)

  // Main-memory regions are reachable from both I$ and D$; tag each
  // bridge's endpoint independently so the PMA model stays consistent.
  val iVirts = for (r <- mainRegions) yield new VirtualEndpoint(iBridge.down, r.mapping) {
    self.addTag(PMA.MAIN)
    if (r.isExecutable) self.addTag(PMA.EXECUTABLE)
  }
  val dVirts = for (r <- mainRegions) yield new VirtualEndpoint(dBridge.down, r.mapping) {
    self.addTag(PMA.MAIN)
    if (r.isExecutable) self.addTag(PMA.EXECUTABLE)
  }
  val ioVirts = for (r <- ioRegions) yield new VirtualEndpoint(ioBridge.down, r.mapping) {
    if (r.isExecutable) self.addTag(PMA.EXECUTABLE)
  }

  val mti, msi, mei = InterruptNode.master()
  cpu.priv.get.mti << mti
  cpu.priv.get.msi << msi
  cpu.priv.get.mei << mei

  val patcher = Fiber build new AreaRoot {
    val intMTimer    = in Bool() setName("int_m_timer")
    val intMSoftware = in Bool() setName("int_m_software")
    val intMExternal = in Bool() setName("int_m_external")
    mti.flag := intMTimer
    msi.flag := intMSoftware
    mei.flag := intMExternal

    val priv = cpu.priv.get
    if (priv.plugin.p.withRdTime) {
      val rdtime = in UInt(64 bits) setName("rdtime")
      priv.rdtime := rdtime
    }

    val iAxi = master(iBridge.down.get).setName("i_axi")
    val dAxi = master(dBridge.down.get).setName("d_axi")
    val pAxi = master(ioBridge.down.get).setName("p_axi")
    Axi4SpecRenamer(iAxi)
    Axi4SpecRenamer(dAxi)
    Axi4SpecRenamer(pAxi)
  }
}

object GenOpenFpgaVexii extends App {
  val param = new ParamSimple()
  val regions = ArrayBuffer[PmaRegion]()

  assert(new scopt.OptionParser[Unit]("OpenFpgaVexii") {
    help("help").text("openfpgaOS VexiiRiscv generator (Zicbom, no coherency hub)")
    param.addOptions(this)
    ParamSimple.addOptionRegion(this, regions)
  }.parse(args, ()).nonEmpty)

  param.lsuL1Coherency = false
  if (regions.isEmpty) regions ++= ParamSimple.defaultPma

  SpinalConfig(targetDirectory = ".").generateVerilog(new OpenFpgaVexii(param, regions))
}
