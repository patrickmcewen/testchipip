package testchipip.ctc

import chisel3._
import chisel3.util._
import chisel3.experimental.dataview._

import org.chipsalliance.cde.config.{Parameters, Field, Config}
import freechips.rocketchip.subsystem._
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.tilelink._
import freechips.rocketchip.prci._
import freechips.rocketchip.util._

import testchipip.serdes._

// ============================================================================
// Wide-flit CTC: 256-bit flits with packed cmd+addr, multiple TL beats/flit.
// Separate from the original 32-bit-flit CTC to avoid touching proven code.
// ============================================================================

// ---------------------------------------------------------------------------
// WideTileLinkToCTC — host-side TL slave.
// Receives TL requests (8-byte beats) and serializes into wide flits.
// Cmd flit layout: [reserved | lg_size(3:0) | addr(63:0) | len-1(15:0) | cmd(1:0)]
// Data flits: flitWidth bits of packed TL beat data.
// ---------------------------------------------------------------------------
class WideTileLinkToCTC(sinkIds: Int = 1, val beatBytes: Int = 8, baseAddr: BigInt = 0,
                        size: BigInt = 1024, val maxBeats: Int = 4, val flitWidth: Int = 256)
                       (implicit p: Parameters) extends LazyModule {
  val addrSet = AddressSet(baseAddr, size - 1)
  val node = TLManagerNode(Seq(TLSlavePortParameters.v1(
    managers = Seq(TLSlaveParameters.v2(
      address = Seq(addrSet),
      regionType = RegionType.UNCACHED,
      supports = TLMasterToSlaveTransferSizes(
        putFull = TransferSizes(1, beatBytes * maxBeats),
        get = TransferSizes(1, beatBytes * maxBeats)
      ),
      fifoId = Some(0))),
    beatBytes = beatBytes)))

  lazy val module = new WideTileLinkToCTCModule(this)
}

class WideTileLinkToCTCModule(outer: WideTileLinkToCTC) extends LazyModuleImp(outer) {
  val flitWidth = outer.flitWidth
  val io = IO(new Bundle {
    val flit = new DecoupledFlitIO(flitWidth)
  })

  val (mem, edge) = outer.node.in(0)
  dontTouch(mem.d.bits.size)

  val cmdLen = 2
  val lenLen = 16
  val addrLen = 64                          // flit-format address field width
  val tlAddrBits = edge.bundle.addressBits  // actual TL address width
  val dataBits = mem.params.dataBits
  val beatBytes = dataBits / 8
  assert(beatBytes == outer.beatBytes, "Beat bytes mismatch")

  val nBeatsPerFlit = flitWidth / dataBits
  val flitBytes = flitWidth / 8
  val lgFlitBytes = log2Ceil(flitBytes)
  val lgBeatBytes = log2Ceil(beatBytes)
  val fullMask = ((1 << nBeatsPerFlit) - 1).U(nBeatsPerFlit.W)

  // Core registers
  val len = Reg(UInt(lenLen.W))
  val ctc_len = Reg(UInt(lenLen.W))
  val a_lg_size = Reg(UInt(8.W))       // lg_size for CTC cmd flit
  val a_source = Reg(UInt(edge.bundle.sourceBits.W))
  val d_lg_size = Reg(UInt(8.W))       // lg_size for TL D-channel ack
  dontTouch(a_lg_size)
  val cmd = Reg(UInt(cmdLen.W))
  val addr = Reg(UInt(addrLen.W))
  val body = Reg(Vec(nBeatsPerFlit, UInt(dataBits.W)))
  val beat_idx = Reg(UInt(log2Ceil(nBeatsPerFlit + 1).W))
  val remaining_beats = Reg(UInt(16.W))
  val dbgEnable = PlusArg("ctc_bridge_debug", width = 1, default = 0) =/= 0.U
  val dbgCycle = RegInit(0.U(64.W))

  // Write coalescing registers
  val buf_row = Reg(UInt(tlAddrBits.W))
  val buf_mask = RegInit(0.U(nBeatsPerFlit.W))
  val is_flush = RegInit(false.B)

  // Pending request registers (saved during flush)
  val has_pending = RegInit(false.B)
  val pend_opcode = Reg(UInt(3.W))
  val pend_addr = Reg(UInt(tlAddrBits.W))
  val pend_source = Reg(UInt(edge.bundle.sourceBits.W))
  val pend_data = Reg(UInt(dataBits.W))
  val pend_size = Reg(UInt(edge.bundle.sizeBits.W))

  val (s_idle :: s_buf_ack :: s_send_cmd :: s_w_collect :: s_w_send ::
       s_recv_ack :: s_w_ack ::
       s_r_recv_data :: s_r_send :: s_reject :: s_replay :: Nil) = Enum(11)
  val state = RegInit(s_idle)

  // Address decode wires
  val a_row = Cat(mem.a.bits.address(tlAddrBits-1, lgFlitBytes), 0.U(lgFlitBytes.W))
  val a_word = mem.a.bits.address(lgFlitBytes-1, lgBeatBytes)
  val a_is_write = edge.hasData(mem.a.bits)
  val a_is_single_beat = mem.a.bits.size === lgBeatBytes.U
  val a_same_row = a_row === buf_row
  val new_mask = buf_mask | (1.U << a_word)
  val buf_dirty = buf_mask.orR

  // Cmd flit: [reserved | lg_size(3:0) | addr(63:0) | len-1(15:0) | cmd(1:0)]
  val cmd_flit = Cat(0.U((flitWidth - 86).W), a_lg_size(3, 0), addr, len - 1.U, cmd)

  // Read data: extract correct word within flit based on original address
  val word_in_flit = addr(lgFlitBytes-1, lgBeatBytes)

  // Flit IO
  io.flit.out.valid := state.isOneOf(s_send_cmd, s_w_send)
  io.flit.out.bits := MuxCase(0.U(flitWidth.W), Seq(
    (state === s_send_cmd) -> cmd_flit,
    (state === s_w_send)   -> body.asUInt
  )).asTypeOf(io.flit.out.bits)
  io.flit.in.ready := state === s_recv_ack || state === s_r_recv_data

  // TL ack messages
  val tl_write_ack = edge.AccessAck(a_source, d_lg_size)
  val tl_buf_ack = edge.AccessAck(a_source, lgBeatBytes.U)
  val tl_read_ack = edge.AccessAck(a_source, d_lg_size, body(beat_idx + word_in_flit))

  // TL channel defaults
  mem.a.ready := state.isOneOf(s_idle, s_w_collect)
  mem.b.valid := false.B
  mem.c.ready := false.B
  mem.d.valid := state.isOneOf(s_buf_ack, s_r_send) || (state === s_w_ack && !is_flush)
  mem.d.bits := MuxCase(tl_write_ack, Seq(
    (state === s_buf_ack) -> tl_buf_ack,
    (state === s_r_send)  -> tl_read_ack
  ))
  mem.e.ready := false.B

  dbgCycle := dbgCycle + 1.U

  // Helper: save pending request and set up flush
  def savePendingAndFlush(): Unit = {
    when (dbgEnable) {
      printf(p"[WCTC][FLUSH] cyc=${Hexadecimal(dbgCycle)} op=${mem.a.bits.opcode} addr=${Hexadecimal(mem.a.bits.address)} size=${mem.a.bits.size} src=${mem.a.bits.source} row=${Hexadecimal(buf_row)} mask=${Hexadecimal(buf_mask)}\n")
    }
    pend_opcode := mem.a.bits.opcode
    pend_addr   := mem.a.bits.address
    pend_source := mem.a.bits.source
    pend_data   := mem.a.bits.data
    pend_size   := mem.a.bits.size
    has_pending := true.B
    is_flush    := true.B
    cmd         := CTCCommand.write_req
    addr        := buf_row
    len         := 1.U
    ctc_len     := 0.U
    a_lg_size   := lgFlitBytes.U
    remaining_beats := 0.U
    state       := s_send_cmd
  }

  // Helper: set up normal (non-coalesced) request
  def setupNormalRequest(): Unit = {
    val total_bytes = 1.U << mem.a.bits.size
    val total_beats = total_bytes / beatBytes.U
    val total_flits = (total_bytes + (flitBytes - 1).U) / flitBytes.U
    len := total_flits
    ctc_len := total_flits - 1.U
    a_lg_size := mem.a.bits.size
    d_lg_size := mem.a.bits.size
    a_source := mem.a.bits.source
    cmd := Mux(mem.a.bits.opcode === TLMessages.Get, CTCCommand.read_req, CTCCommand.write_req)
    addr := mem.a.bits.address
    body(0) := mem.a.bits.data
    for (i <- 1 until nBeatsPerFlit) { body(i) := 0.U }
    beat_idx := 1.U
    remaining_beats := total_beats - 1.U
    is_flush := false.B
    state := Mux(mem.a.bits.size >= lgBeatBytes.U, s_send_cmd, s_reject)
    when (dbgEnable) {
      when (mem.a.bits.opcode === TLMessages.Get) {
        printf(p"[WCTC][REQ][GET] cyc=${Hexadecimal(dbgCycle)} addr=${Hexadecimal(mem.a.bits.address)} size=${mem.a.bits.size} src=${mem.a.bits.source} flits=${total_flits} beats=${total_beats}\n")
      } .otherwise {
        printf(p"[WCTC][REQ][PUT] cyc=${Hexadecimal(dbgCycle)} addr=${Hexadecimal(mem.a.bits.address)} size=${mem.a.bits.size} src=${mem.a.bits.source} flits=${total_flits} beats=${total_beats}\n")
      }
    }
  }

  // s_idle: accept TL A requests with write coalescing
  when (state === s_idle && mem.a.valid) {
    when (a_is_write && a_is_single_beat) {
      // Single-beat write: coalesce into buffer
      when (buf_dirty && !a_same_row) {
        // Different row: flush current buffer, save this Put for replay
        savePendingAndFlush()
      } .otherwise {
        // Same row or empty buffer: add word to buffer
        when (!buf_dirty) { body.foreach(_ := 0.U) }
        body(a_word) := mem.a.bits.data
        buf_mask := new_mask
        buf_row := a_row
        a_source := mem.a.bits.source
        when (new_mask === fullMask) {
          // Buffer full: send full-row flit
          when (dbgEnable) {
            printf(p"[WCTC][BUF_FULL] cyc=${Hexadecimal(dbgCycle)} row=${Hexadecimal(a_row)} src=${mem.a.bits.source} mask=${Hexadecimal(new_mask)}\n")
          }
          cmd := CTCCommand.write_req
          addr := a_row
          len := 1.U
          ctc_len := 0.U
          a_lg_size := lgFlitBytes.U
          d_lg_size := lgBeatBytes.U
          remaining_beats := 0.U
          is_flush := false.B
          state := s_send_cmd
        } .otherwise {
          state := s_buf_ack
        }
      }
    } .elsewhen (!a_is_write) {
      // Read: flush buffer if dirty, then process
      when (buf_dirty) {
        savePendingAndFlush()
      } .otherwise {
        setupNormalRequest()
      }
    } .otherwise {
      // Multi-beat write: flush buffer if dirty, then process normally
      when (buf_dirty) {
        savePendingAndFlush()
      } .otherwise {
        setupNormalRequest()
      }
    }
  }

  // s_buf_ack: ack individual buffered Put on D channel
  when (state === s_buf_ack && mem.d.ready) {
    state := s_idle
  }

  // s_send_cmd: send cmd+addr flit
  when (state === s_send_cmd && io.flit.out.ready) {
    when (dbgEnable) {
      printf(p"[WCTC][SEND_CMD] cyc=${Hexadecimal(dbgCycle)} cmd=${cmd} addr=${Hexadecimal(addr)} len=${len} src=${a_source} flush=${is_flush}\n")
      assert(len =/= 0.U, "WideCTC attempted to send a zero-length command")
    }
    state := Mux(cmd === CTCCommand.read_req, s_recv_ack,
      Mux(remaining_beats === 0.U || beat_idx >= nBeatsPerFlit.U, s_w_send, s_w_collect))
  }

  // s_w_collect: collect more TL A beats into body (for multi-beat writes)
  when (state === s_w_collect && mem.a.valid) {
    body(beat_idx) := mem.a.bits.data
    beat_idx := beat_idx + 1.U
    remaining_beats := remaining_beats - 1.U
    when (beat_idx === (nBeatsPerFlit - 1).U || remaining_beats === 1.U) {
      state := s_w_send
    }
  }

  // s_w_send: send data flit
  when (state === s_w_send && io.flit.out.ready) {
    when (dbgEnable && (beat_idx === 0.U || len === 1.U)) {
      printf(p"[WCTC][WRITE_DATA] cyc=${Hexadecimal(dbgCycle)} beat=${beat_idx} len=${len} src=${a_source}\n")
    }
    len := len - 1.U
    when (len === 1.U) {
      state := s_recv_ack
    } .otherwise {
      beat_idx := 0.U
      for (i <- 0 until nBeatsPerFlit) { body(i) := 0.U }
      state := s_w_collect
    }
  }

  // s_recv_ack: receive ack flit from peer
  when (state === s_recv_ack && io.flit.in.valid) {
    when (dbgEnable) {
      val ack_cmd = Mux(cmd === CTCCommand.read_req, CTCCommand.read_ack, CTCCommand.write_ack)
      assert(io.flit.in.bits.flit(lenLen - 1, 0) === ctc_len, "WideCTC mismatch in CTC length")
      assert(io.flit.in.bits.flit(cmdLen + lenLen - 1, lenLen) === ack_cmd, "WideCTC mismatch in CTC command")
      printf(p"[WCTC][RECV_ACK] cyc=${Hexadecimal(dbgCycle)} cmd=${cmd} addr=${Hexadecimal(addr)} len=${len} src=${a_source}\n")
    }
    state := Mux(cmd === CTCCommand.read_req, s_r_recv_data, s_w_ack)
  }

  // s_w_ack: ack last Put (if not flush), then handle pending
  when (state === s_w_ack) {
    when (is_flush) {
      // Flush complete — no D ack needed (earlier Puts already acked)
      when (dbgEnable) {
        printf(p"[WCTC][FLUSH_DONE] cyc=${Hexadecimal(dbgCycle)} row=${Hexadecimal(buf_row)} pending=${has_pending}\n")
      }
      buf_mask := 0.U
      body.foreach(_ := 0.U)
      state := Mux(has_pending, s_replay, s_idle)
    } .elsewhen (mem.d.ready) {
      // Coalesced or multi-beat write complete — ack the triggering Put
      when (dbgEnable) {
        printf(p"[WCTC][TL_D][WRITE_ACK] cyc=${Hexadecimal(dbgCycle)} src=${a_source} len=${len} row=${Hexadecimal(buf_row)}\n")
      }
      buf_mask := 0.U
      state := s_idle
    }
  }

  // s_replay: re-process saved pending request after flush
  when (state === s_replay) {
    when (dbgEnable) {
      printf(p"[WCTC][REPLAY] cyc=${Hexadecimal(dbgCycle)} pending_opcode=${pend_opcode} pending_addr=${Hexadecimal(pend_addr)} pending_src=${pend_source} flush=${is_flush}\n")
    }
    has_pending := false.B
    val p_row = Cat(pend_addr(tlAddrBits-1, lgFlitBytes), 0.U(lgFlitBytes.W))
    val p_word = pend_addr(lgFlitBytes-1, lgBeatBytes)
    val p_is_write = pend_opcode === TLMessages.PutFullData || pend_opcode === TLMessages.PutPartialData
    val p_is_single = pend_size === lgBeatBytes.U

    when (p_is_write && p_is_single) {
      // Replayed single-beat write: start fresh buffer
      body.foreach(_ := 0.U)
      body(p_word) := pend_data
      buf_mask := 1.U << p_word
      buf_row := p_row
      a_source := pend_source
      state := s_buf_ack
    } .elsewhen (!p_is_write) {
      // Replayed read
      val total_bytes = 1.U << pend_size
      val total_beats = total_bytes / beatBytes.U
      val total_flits = (total_bytes + (flitBytes - 1).U) / flitBytes.U
      len := total_flits
      ctc_len := total_flits - 1.U
      a_lg_size := pend_size
      d_lg_size := pend_size
      a_source := pend_source
      cmd := CTCCommand.read_req
      addr := pend_addr
      for (i <- 0 until nBeatsPerFlit) { body(i) := 0.U }
      beat_idx := 0.U
      remaining_beats := total_beats - 1.U
      is_flush := false.B
      state := s_send_cmd
    } .otherwise {
      // Replayed multi-beat write
      val total_bytes = 1.U << pend_size
      val total_beats = total_bytes / beatBytes.U
      val total_flits = (total_bytes + (flitBytes - 1).U) / flitBytes.U
      len := total_flits
      ctc_len := total_flits - 1.U
      a_lg_size := pend_size
      d_lg_size := pend_size
      a_source := pend_source
      cmd := CTCCommand.write_req
      addr := pend_addr
      body(0) := pend_data
      for (i <- 1 until nBeatsPerFlit) { body(i) := 0.U }
      beat_idx := 1.U
      remaining_beats := total_beats - 1.U
      is_flush := false.B
      state := s_send_cmd
    }
  }

  // s_r_recv_data: receive data flit for reads
  when (state === s_r_recv_data && io.flit.in.valid) {
    when (dbgEnable) {
      printf(p"[WCTC][READ_DATA] cyc=${Hexadecimal(dbgCycle)} addr=${Hexadecimal(addr)} beat_idx=${beat_idx} src=${a_source}\n")
    }
    body := io.flit.in.bits.flit.asTypeOf(body)
    beat_idx := 0.U
    len := len - 1.U
    state := s_r_send
  }

  // s_r_send: send TL D-channel read data (one beat at a time)
  when (state === s_r_send && mem.d.ready) {
    when (dbgEnable && (beat_idx === 0.U || remaining_beats === 1.U)) {
      printf(p"[WCTC][TL_D][READ_ACK] cyc=${Hexadecimal(dbgCycle)} src=${a_source} len=${len} row=${Hexadecimal(addr)}\n")
    }
    beat_idx := beat_idx + 1.U
    remaining_beats := remaining_beats - 1.U
    when (remaining_beats === 0.U) {
      state := s_idle
    } .elsewhen (beat_idx === (nBeatsPerFlit - 1).U) {
      state := s_r_recv_data  // need another data flit
    }
  }

  // s_reject: sub-word transaction
  when (state === s_reject && mem.d.ready) {
    when (dbgEnable) {
      printf(p"[WCTC][REJECT] cyc=${Hexadecimal(dbgCycle)} addr=${Hexadecimal(addr)} src=${a_source} size=${mem.a.bits.size}\n")
    }
    state := s_idle
  }
}

// ---------------------------------------------------------------------------
// WideCTCToTileLink — chiplet-side TL master.
// Receives wide flits and issues TL requests to the chiplet SBUS.
// ---------------------------------------------------------------------------
class WideCTCToTileLink(sourceIds: Int = 1, val flitWidth: Int = 256)
                       (implicit p: Parameters) extends LazyModule {
  val node = TLClientNode(Seq(TLMasterPortParameters.v1(Seq(TLClientParameters(
    name = "ctc", sourceId = IdRange(0, sourceIds))))))

  lazy val module = new WideCTCToTileLinkModule(this)
}

class WideCTCToTileLinkModule(outer: WideCTCToTileLink) extends LazyModuleImp(outer) {
  val flitWidth = outer.flitWidth
  val io = IO(new Bundle {
    val flit = new DecoupledFlitIO(flitWidth)
  })

  val (mem, edge) = outer.node.out(0)
  require(edge.manager.minLatency > 0)

  val cmdLen = 2
  val lenLen = 16
  val addrLen = 64
  val dataBits = mem.params.dataBits
  val beatBytes = dataBits / 8
  val nBeatsPerFlit = flitWidth / dataBits
  val flitBytes = flitWidth / 8

  val len = Reg(UInt(lenLen.W))          // data flits remaining
  val ctc_len = Reg(UInt(lenLen.W))      // original len-1 for ack
  val cmd = Reg(UInt(cmdLen.W))
  val addr = Reg(UInt(addrLen.W))        // original address (for ack)
  val tladdr = Reg(UInt(addrLen.W))      // current TL address (increments)
  val lg_size = Reg(UInt(4.W))
  val body = Reg(Vec(nBeatsPerFlit, UInt(dataBits.W)))
  val beat_idx = Reg(UInt(log2Ceil(nBeatsPerFlit + 1).W))
  val ack = Reg(Bool())                  // ack flit sent?
  val dbgEnable = PlusArg("ctc_bridge_debug", width = 1, default = 0) =/= 0.U
  val dbgCycle = RegInit(0.U(64.W))

  val (s_cmd :: s_r_req :: s_r_data :: s_send_ack ::
       s_r_body :: s_w_body :: s_w_data :: s_w_wait :: Nil) = Enum(8)
  val state = RegInit(s_cmd)

  // Ack flit: [reserved | lg_size | addr | len-1 | ack_cmd]
  val ack_cmd = Mux(cmd === CTCCommand.read_req, CTCCommand.read_ack, CTCCommand.write_ack)
  val ack_flit = Cat(0.U((flitWidth - 86).W), lg_size, addr, ctc_len, ack_cmd)

  // TL requests: beat-sized, address aligned to beat boundary
  val tl_beat_lgsize = log2Ceil(beatBytes).U
  val aligned_tladdr = Cat(tladdr(addrLen-1, log2Ceil(beatBytes)), 0.U(log2Ceil(beatBytes).W))
  val tl_read_req = edge.Get(
    fromSource = 0.U, toAddress = aligned_tladdr, lgSize = tl_beat_lgsize)._2
  val tl_write_req = edge.Put(
    fromSource = 0.U, toAddress = aligned_tladdr, lgSize = tl_beat_lgsize,
    data = body(beat_idx))._2

  // Flit IO
  io.flit.in.ready := state.isOneOf(s_cmd, s_w_body)
  io.flit.out.valid := (state === s_send_ack) || (state === s_r_body)
  io.flit.out.bits := Mux(state === s_send_ack,
    ack_flit, body.asUInt).asTypeOf(io.flit.out.bits)

  // TL IO
  mem.a.valid := state.isOneOf(s_r_req, s_w_data)
  mem.a.bits := Mux(state === s_r_req, tl_read_req, tl_write_req)
  mem.b.ready := false.B
  mem.c.valid := false.B
  mem.d.ready := state.isOneOf(s_r_data, s_w_data, s_w_wait)
  mem.e.valid := false.B

  dbgCycle := dbgCycle + 1.U

  // s_cmd: receive cmd+addr flit
  when (state === s_cmd && io.flit.in.valid) {
    val flit = io.flit.in.bits.flit
    when (dbgEnable) {
      printf(p"[WCTC][RX_CMD] cyc=${Hexadecimal(dbgCycle)} cmd=${flit(cmdLen - 1, 0)} addr=${Hexadecimal(flit(addrLen + lenLen + cmdLen - 1, lenLen + cmdLen))} len=${flit(lenLen + cmdLen - 1, cmdLen) + 1.U} lg=${flit(addrLen + lenLen + cmdLen + 3, addrLen + lenLen + cmdLen)}\n")
      assert(flit(cmdLen - 1, 0) === CTCCommand.read_req || flit(cmdLen - 1, 0) === CTCCommand.write_req,
        "WideCTC received an invalid command")
      assert(flit(lenLen + cmdLen - 1, cmdLen) =/= 0.U, "WideCTC received zero-length CTC command")
    }
    cmd := flit(cmdLen - 1, 0)
    len := flit(lenLen + cmdLen - 1, cmdLen) + 1.U
    ctc_len := flit(lenLen + cmdLen - 1, cmdLen)
    addr := flit(addrLen + lenLen + cmdLen - 1, lenLen + cmdLen)
    tladdr := flit(addrLen + lenLen + cmdLen - 1, lenLen + cmdLen)
    lg_size := flit(addrLen + lenLen + cmdLen + 3, addrLen + lenLen + cmdLen)
    ack := false.B
    beat_idx := 0.U
    body.foreach(_ := 0.U)
    state := Mux(flit(cmdLen - 1, 0) === CTCCommand.read_req, s_r_req, s_w_body)
  }

  // ---- Read path ----
  // s_r_req: issue TL Get for current beat
  when (state === s_r_req && mem.a.ready) {
    when (dbgEnable) {
      printf(p"[WCTC][TL_A][GET] cyc=${Hexadecimal(dbgCycle)} addr=${Hexadecimal(aligned_tladdr)} beat_idx=${beat_idx} cmd=${cmd}\n")
    }
    state := s_r_data
  }

  // s_r_data: receive TL D data, store in body
  when (state === s_r_data && mem.d.valid) {
    when (dbgEnable && (beat_idx === 0.U || beat_idx === (nBeatsPerFlit - 1).U)) {
      printf(p"[WCTC][TL_D][GET_DATA] cyc=${Hexadecimal(dbgCycle)} addr=${Hexadecimal(tladdr)} beat_idx=${beat_idx} data=${Hexadecimal(mem.d.bits.data)}\n")
    }
    body(beat_idx) := mem.d.bits.data
    when (beat_idx === (nBeatsPerFlit - 1).U) {
      beat_idx := 0.U
      state := Mux(!ack, s_send_ack, s_r_body)
    } .otherwise {
      beat_idx := beat_idx + 1.U
      tladdr := tladdr + beatBytes.U
      state := s_r_req
    }
  }

  // s_send_ack: send ack flit (once, before first data flit)
  when (state === s_send_ack && io.flit.out.ready) {
    when (dbgEnable) {
      printf(p"[WCTC][SEND_ACK] cyc=${Hexadecimal(dbgCycle)} cmd=${cmd} addr=${Hexadecimal(addr)} len=${len} ctc_len=${ctc_len}\n")
      assert(ack_flit(cmdLen - 1, 0) === ack_cmd, "WideCTC ack flit command mismatch")
    }
    ack := true.B
    state := Mux(cmd === CTCCommand.read_req, s_r_body, s_cmd)
  }

  // s_r_body: send data flit to peer
  when (state === s_r_body && io.flit.out.ready) {
    when (dbgEnable && (len === 1.U || len === ctc_len + 1.U)) {
      printf(p"[WCTC][RX_DATA] cyc=${Hexadecimal(dbgCycle)} addr=${Hexadecimal(addr)} len=${len} ctc_len=${ctc_len}\n")
    }
    len := len - 1.U
    when (len === 1.U) {
      state := s_cmd
    } .otherwise {
      beat_idx := 0.U
      tladdr := tladdr + beatBytes.U
      state := s_r_req
    }
  }

  // ---- Write path (pipelined) ----
  // s_w_body: receive data flit from peer
  when (state === s_w_body && io.flit.in.valid) {
    when (dbgEnable) {
      printf(p"[WCTC][RX_WDATA] cyc=${Hexadecimal(dbgCycle)} addr=${Hexadecimal(addr)} len=${len} ctc_len=${ctc_len}\n")
    }
    body := io.flit.in.bits.flit.asTypeOf(body)
    beat_idx := 0.U
    state := s_w_data
  }

  // s_w_data: issue TL Put and handle ack in same state.
  // If ack arrives same cycle as Put fires, advance immediately (1 cycle total).
  when (state === s_w_data) {
    when (mem.a.ready) {
      when (dbgEnable) {
        printf(p"[WCTC][TL_A][PUT] cyc=${Hexadecimal(dbgCycle)} addr=${Hexadecimal(aligned_tladdr)} beat_idx=${beat_idx} data=${Hexadecimal(body(beat_idx))}\n")
      }
      when (mem.d.valid) {
        // Same-cycle ack: advance immediately without going through s_w_wait.
        when (beat_idx === (nBeatsPerFlit - 1).U) {
          len := len - 1.U
          when (len === 1.U) {
            state := s_send_ack
          } .otherwise {
            state := s_w_body
          }
        } .otherwise {
          beat_idx := beat_idx + 1.U
          tladdr := tladdr + beatBytes.U
          // stay in s_w_data for next beat
        }
      } .otherwise {
        state := s_w_wait  // ack not yet available, wait
      }
    }
  }

  // s_w_wait: fallback if ack didn't arrive in same cycle as Put
  when (state === s_w_wait && mem.d.valid) {
    when (dbgEnable) {
      printf(p"[WCTC][TL_D][PUT_ACK] cyc=${Hexadecimal(dbgCycle)} addr=${Hexadecimal(tladdr)} beat_idx=${beat_idx} len=${len} ctc_len=${ctc_len}\n")
    }
    when (beat_idx === (nBeatsPerFlit - 1).U) {
      len := len - 1.U
      when (len === 1.U) {
        state := s_send_ack
      } .otherwise {
        state := s_w_body
      }
    } .otherwise {
      beat_idx := beat_idx + 1.U
      tladdr := tladdr + beatBytes.U
      state := s_w_data
    }
  }
}

// ---------------------------------------------------------------------------
// CanHavePeripheryWideCTC — cake trait using the wide-flit classes.
// Uses CTCKey with flitWidth to parameterize.
// ---------------------------------------------------------------------------
case object WideCTCKey extends Field[Option[CTCParams]](None)

trait CanHavePeripheryWideCTC { this: BaseSubsystem =>
  private val portName = "wide_ctc"

  val wide_ctc_name = s"wide_ctc"
  val (wide_ctc2tl, wide_tl2ctc, wide_ctc_io) = p(WideCTCKey) match {
    case Some(params) => {

      val phyParams = CreditedSourceSyncSerialPhyParams(
        phitWidth = params.phitWidth,
        flitWidth = params.flitWidth,
        freqMHz = params.phyFreqMHz,
        flitBufferSz = 16
      )

      lazy val slave_bus = locateTLBusWrapper(params.managerBus.get)
      lazy val master_bus = locateTLBusWrapper(params.clientBus.get)

      val ctc_domain = LazyModule(new ClockSinkDomain(name=Some(s"WideCTC")))
      ctc_domain.clockNode := slave_bus.fixedClockNode

      require(slave_bus.dtsFrequency.isDefined,
        s"Slave bus ${slave_bus.busName} must provide a frequency")
      require(master_bus.dtsFrequency.isDefined,
        s"Master bus ${master_bus.busName} must provide a frequency")
      require(slave_bus.dtsFrequency == master_bus.dtsFrequency,
        s"Mismatching slave freq ${slave_bus.dtsFrequency} != master freq ${master_bus.dtsFrequency}")

      // slave — wide-flit version
      val ctc2tl = ctc_domain { LazyModule(new WideCTCToTileLink(flitWidth = params.flitWidth)(p)) }
      // master — wide-flit version
      val tl2ctc = ctc_domain { LazyModule(new WideTileLinkToCTC(
        baseAddr = params.address, size = params.size, flitWidth = params.flitWidth)(p)) }

      slave_bus.coupleTo(portName) { tl2ctc.node := TLBuffer() := _ }
      master_bus.coupleFrom(portName) { _ := TLBuffer() := ctc2tl.node }

      val serial_tl_clock_freqMHz = CreditedSourceSyncSerialPhyParams().freqMHz
      val serial_tl_clock_node = ctc_domain { ClockSinkNode(Seq(ClockSinkParameters(take=Some(ClockParameters(serial_tl_clock_freqMHz))))) }
      serial_tl_clock_node := ClockGroup()(p, ValName(s"${wide_ctc_name}_clock")) := allClockGroupsNode

      val phit_io = ctc_domain { InModuleBody {
        val phit_io = IO(phyParams.genIO).suggestName(wide_ctc_name)

        val outgoing_clock = serial_tl_clock_node.in.head._1.clock
        val outgoing_reset = ResetCatchAndSync(outgoing_clock, ctc2tl.module.reset.asBool)
        val incoming_clock = phit_io.clock_in
        val incoming_reset = ResetCatchAndSync(incoming_clock, phit_io.reset_in.asBool)
        phit_io.clock_out := outgoing_clock
        phit_io.reset_out := outgoing_reset.asAsyncReset
        val phy = Module(new CreditedSerialPhy(2, phyParams))
        phy.io.incoming_clock := incoming_clock
        phy.io.incoming_reset := incoming_reset
        phy.io.outgoing_clock := outgoing_clock
        phy.io.outgoing_reset := outgoing_reset
        phy.io.inner_clock := ctc2tl.module.clock
        phy.io.inner_reset := ctc2tl.module.reset
        phy.io.inner_ser(0).in <> ctc2tl.module.io.flit.in
        phy.io.inner_ser(0).out <> tl2ctc.module.io.flit.out
        phy.io.inner_ser(1).in <> tl2ctc.module.io.flit.in
        phy.io.inner_ser(1).out <> ctc2tl.module.io.flit.out

        phy.io.outer_ser <> phit_io.viewAsSupertype(new ValidPhitIO(phyParams.phitWidth))
        phit_io
      }}

      val outer_io = InModuleBody {
        val outer_io = IO(phyParams.genIO).suggestName(wide_ctc_name)
        outer_io <> phit_io
        outer_io
      }

      (ctc2tl, tl2ctc, Some(outer_io))
    }
    case None => (None, None, None)
  }
}

class WithWideCTC(params: CTCParams = CTCParams()) extends Config((site, here, up) => {
  case WideCTCKey => Some(params)
})
