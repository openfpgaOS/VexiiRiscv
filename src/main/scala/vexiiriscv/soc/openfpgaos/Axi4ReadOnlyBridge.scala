package vexiiriscv.soc.openfpgaos

import spinal.core._
import spinal.core.fiber._
import spinal.lib._
import spinal.lib.bus.amba4.axi._
import spinal.lib.bus.tilelink
import spinal.lib.bus.tilelink.{ContextAsyncBufferFull, M2sSupport, M2sTransfers, NodeParameters, Opcode, SizeRange}
import spinal.lib.bus.tilelink.fabric.Node
import spinal.lib.system.tag.{MemoryConnection, MemoryTransferTag}

/**
 * Read-only variant of spinal.lib.bus.tilelink.Axi4Bridge.
 *
 * Upstream TileLink node that only emits GET cannot use the standard
 * Axi4Bridge because it has no `mask` field on the A channel — the
 * stock bridge assigns `io.down.w.strb := buffer.mask` unconditionally
 * and that fails at elaboration with a null reference.
 *
 * This bridge drops the W/B path entirely and ties the AW channel off.
 * It is intended for instruction-fetch buses which never issue PUTs.
 */
class Axi4ReadOnlyBridgeBase(p : NodeParameters, withAxi3 : Boolean = false, forceAxi4Len : Boolean = false) extends Component {
  val axiConfig = tilelink.Axi4Bridge.getAxi4Config(p, withAxi3, forceAxi4Len)
  val io = new Bundle {
    val up   = slave  port tilelink.Bus(p)
    val down = master port Axi4(axiConfig)
  }

  // Tie off all write-side channels — upstream only issues GET.
  io.down.aw.valid   := False
  io.down.aw.addr    := 0
  io.down.aw.id      := 0
  io.down.aw.len     := 0
  io.down.aw.size    := 0
  io.down.aw.setBurstINCR()
  io.down.aw.allStrb := False

  io.down.w.valid := False
  io.down.w.data  := 0
  io.down.w.strb  := 0
  io.down.w.last  := False
  if (withAxi3) io.down.w.id := 0

  io.down.b.ready := False

  val a = new Area {
    val ctxFull = False
    val halted  = io.up.a.haltWhen(ctxFull)

    val ctx = ContextAsyncBufferFull(p.m.sourceWidth, io.up.p.size())
    ctx.io.bind(ctxFull, io.up.a, io.up.d)
    ctx.io.add.context := io.up.a.size

    val buffered = halted.pipelined(halfRate = true)

    io.down.ar.valid := buffered.valid
    buffered.ready   := io.down.ar.ready

    val len = buffered.sizeToBeatMinusOne().resize(axiConfig.lenWidth bits)
    val sizeMapping = (0 to log2Up(p.m.sizeBytes)).map(_ min log2Up(p.m.dataBytes))
    val sizePerBeat = sizeMapping.map(U(_, axiConfig.sizeWidth bits)).read(buffered.size)
    io.down.ar.addr := buffered.address
    io.down.ar.id   := buffered.source
    io.down.ar.len  := len
    io.down.ar.size := sizePerBeat
    io.down.ar.setBurstINCR()
  }

  val d = new Area {
    a.ctx.io.query.id := io.up.d.source
    io.up.d.arbitrationFrom(io.down.r)
    io.up.d.opcode  := Opcode.D.ACCESS_ACK_DATA()
    io.up.d.param   := 0
    io.up.d.source  := io.down.r.id
    io.up.d.sink    := 0
    io.up.d.denied  := !io.down.r.isOKAY()
    io.up.d.data    := io.down.r.data
    io.up.d.corrupt := False
    io.up.d.size    := a.ctx.io.query.context
  }
}

class Axi4ReadOnlyBridge(withAxi3 : Boolean = false, forceAxi4Len : Boolean = false) extends Area {
  val up   = Node.slave()
  val down = new Handle[Axi4] with SpinalTagReady

  new MemoryConnection {
    override def up          = Axi4ReadOnlyBridge.this.up
    override def down        = Axi4ReadOnlyBridge.this.down
    override def transformers = Nil
    populate()
  }

  down.addTag(new MemoryTransferTag {
    override def get = up.m2s.parameters.emits
  })

  val logic = Fiber build new Area {
    // Accept whatever the upstream proposes that maps onto GET-only traffic.
    up.m2s.supported load up.m2s.proposed.intersect(M2sTransfers.allGetPut)
    up.s2m.none()

    val bridge = new Axi4ReadOnlyBridgeBase(up.bus.p.node, withAxi3, forceAxi4Len)
    bridge.io.up << up.bus
    down.load(cloneOf(bridge.io.down))
    bridge.io.down >> down
  }
}
