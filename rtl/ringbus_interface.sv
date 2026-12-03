// ============================================================================
// Ring bus interface (one per timer device)
//
//        i --> [ ringbus_interface ] --> o            (1 clk, registered)
//                     |   ^
//           bus_* --> |   | <-- rsp_* / irq_*
//                     v   |
//               [ timer_counter ]
//
// Ring byte = {ctrl[1:0], data[7:0]}
//   ctrl 0 Idle, 1 Start, 2 Continue, 3 End
//   Start byte  : {tok, dest[6:0]}
//   2nd byte    : {1'b0, src[6:0]}
//   3rd byte    : {cmd[2:0], reg/aux[4:0]}
//   4th.. bytes : data, little endian, last one has ctrl = End
//
// Every clock exactly one byte goes out for each byte that comes in:
//   * Packet for another device : forwarded unchanged.
//   * Packet for this device    : consumed (bytes go to timer_counter,
//                                 Idle/no-token goes out instead).
//   * Token, nothing to send    : passed on at once.
//   * Token, something to send  : captured; our packet starts as soon as the
//                                 input is idle (Start tok=0), and the token
//                                 goes out as Idle+tok right after our End.
//   * Device 0 puts the first token on the ring after reset.
//
// Sends: ReadResponse (11 bytes) / WriteResponse (3 bytes) to the requester's
//        Src, InterruptRequest (3 bytes, Aux = cause) to 7'h3F.
// Responses are acked from timer_counter at once and queued here.
// ============================================================================
module ringbus_interface #(
    // Lost-token recovery for device 0: if no token is seen for this many
    // clocks, put a new one on the ring. 64 for the single-device course TB
    // (dd.sv). Must be larger than one token lap on the full 48-timer ring
    // (timer.sv sets 200 there).
    parameter int REGEN_CYCLES = 64
    )
    (
    input  logic        clk,
    input  logic        rst,
    input  logic [6:0]  device_addr,

    input  logic        rsp_valid,
    input  logic [2:0]  rsp_cmd,
    input  logic [4:0]  rsp_err,
    input  logic [63:0] rsp_data,

    input  logic        irq_req,
    input  logic [3:0]  irq_cause,

    input  logic        ce,          //not used here (goes to timer_counter)
    input  logic        pulse0,      //not used here
    input  logic        pulse1,      //not used here

    input  logic [9:0]  i,

    output logic        bus_start,
    output logic        bus_valid,
    output logic        bus_end,
    output logic [2:0]  bus_cmd,
    output logic [4:0]  bus_reg,
    output logic [7:0]  bus_wdata,

    output logic        rsp_ack,
    output logic        irq_sent,
    output logic [9:0]  o
);

    localparam logic [6:0]INT_CTRL_ADDR = 7'h3F;   //all InterruptRequests go here

    // 0: Start sent with tok=0, token passed on as Idle+tok right after End
    //    (used: the course TB echoes consumed bytes as Idle with the data
    //    byte kept, so a token on our Start byte would come back as a 2nd token)
    // 1: token rides on the Start byte of our packets
    localparam bit        TOKEN_IN_START = 1'b0;
    localparam int        RSPQ_DEPTH     = 4;      //queued responses

    // Lost-token recovery (device 0 only), see REGEN_CYCLES above.
    localparam bit        TOKEN_REGEN    = 1'b1;

    // ------------------------------------------------------------------------
    // Ring codes
    // ------------------------------------------------------------------------
    localparam logic [1:0]CTRL_IDLE     = 2'b00;
    localparam logic [1:0]CTRL_START    = 2'b01;
    localparam logic [1:0]CTRL_CONTINUE = 2'b10;
    localparam logic [1:0]CTRL_END      = 2'b11;
    localparam logic [9:0]IDLE_NO_TOKEN = {CTRL_IDLE, 8'h00};
    localparam logic [9:0]IDLE_TOKEN    = {CTRL_IDLE, 8'h80};

    localparam logic [2:0]CMD_READ_RSP  = 3'd1;
    localparam logic [2:0]CMD_WRITE_RSP = 3'd3;
    localparam logic [2:0]CMD_INT_REQ   = 3'd4;

    // ------------------------------------------------------------------------
    // Decode of the incoming byte
    // ------------------------------------------------------------------------
    logic [1:0] in_ctrl;
    logic       in_tok;
    logic       in_idle, in_start, in_end;
    logic       in_idle_tok, in_start_tok;

    assign in_ctrl      = i[9:8];
    assign in_tok       = i[7];
    assign in_idle      = (in_ctrl == CTRL_IDLE);
    assign in_start     = (in_ctrl == CTRL_START);
    assign in_end       = (in_ctrl == CTRL_END);
    assign in_idle_tok  = in_idle  && in_tok;
    assign in_start_tok = in_start && in_tok;

    // ========================================================================
    // 1. Receive side: track packets, feed bytes of our packets to the core
    // ========================================================================
    //rx_pos: 0 not in packet, 1 Start seen, 2 Src seen, 3 Cmd seen (data)
    logic [1:0] rx_pos_q,  rx_pos_d;
    logic       rx_mine_q, rx_mine_d;    //current packet is addressed to us
    logic [6:0] src_q,     src_d;        //Src of the packet being received
    logic [6:0] rsp_src_q, rsp_src_d;    //Src of the last finished request
    logic       cur_mine;                //this input byte belongs to our packet

    always_comb begin
        rx_pos_d   = rx_pos_q;
        rx_mine_d  = rx_mine_q;
        src_d      = src_q;
        rsp_src_d  = rsp_src_q;

        bus_start  = 1'b0;
        bus_valid = 1'b0;
        bus_end    = 1'b0;
        bus_cmd    = i[7:5];
        bus_reg    = i[4:0];
        bus_wdata  = i[7:0];
        cur_mine   = 1'b0;

        case (in_ctrl)
            CTRL_IDLE: begin
                rx_pos_d  = 2'd0;
                rx_mine_d = 1'b0;
            end
            CTRL_START: begin
                cur_mine  = (i[6:0] == device_addr);
                rx_pos_d  = 2'd1;
                rx_mine_d = cur_mine;
            end
            default: begin                         //Continue / End
                cur_mine = rx_mine_q && (rx_pos_q != 2'd0);
                if (cur_mine) begin
                    case (rx_pos_q)
                        2'd1: src_d     = i[6:0];          //Src byte
                        2'd2: bus_start = 1'b1;                  //Cmd/Reg byte
                        2'd3: bus_valid = 1'b1;                 //data byte
                        default: ;
                    endcase
                    if (in_end && (rx_pos_q >= 2'd2)) begin
                        bus_end   = 1'b1;
                        rsp_src_d = src_q;
                    end
                end
                if (rx_pos_q != 2'd0 && rx_pos_q != 2'd3) rx_pos_d = rx_pos_q + 2'd1;
                if (in_end) begin
                    rx_pos_d  = 2'd0;
                    rx_mine_d = 1'b0;
                end
            end
        endcase
    end

    // ========================================================================
    // 2. Response queue (core response is acked at once and stored here)
    // ========================================================================
    typedef struct packed {
        logic [6:0] dest;
        logic [2:0] cmd;
        logic [4:0] aux;
        logic [63:0]data;
    } rsp_t;

    localparam int QW = (RSPQ_DEPTH > 1) ? $clog2(RSPQ_DEPTH) : 1;
    localparam logic [QW:0]  Q_DEPTH = RSPQ_DEPTH;
    localparam logic [QW-1:0]Q_LAST  = RSPQ_DEPTH - 1;

    rsp_t           rspq [RSPQ_DEPTH];
    logic [QW-1:0]  q_rd_q, q_wr_q;
    logic [QW:0]    q_cnt_q;
    logic           q_empty, q_full;
    logic           q_push, q_pop;
    rsp_t           core_rsp;

    assign q_empty  = (q_cnt_q == '0);
    assign q_full   = (q_cnt_q == Q_DEPTH);
    assign core_rsp = rsp_t'{dest:rsp_src_q, cmd:rsp_cmd, aux:rsp_err, data:rsp_data};

    // ========================================================================
    // 3. Token handling and transmit
    // ========================================================================
    logic       have_tok_q, have_tok_d;  //we hold the token
    logic       rel_tok_q,  rel_tok_d;   //TOKEN_IN_START=0: release after End
    logic       tx_act_q,   tx_act_d;    //sending one of our packets
    logic [3:0] tx_pos_q,   tx_pos_d;    //next byte index (1..10)
    logic [3:0] tx_last_q,  tx_last_d;   //index of the End byte (2 or 10)
    logic [7:0] tx_cmd_q,   tx_cmd_d;    //{cmd, aux}
    logic [63:0]tx_data_q,  tx_data_d;   //shifted out LSB first

    logic [7:0] notok_q;                 //clocks since a token was seen
    logic       regen;                   //recreate a lost token now
    logic       o_tok;                   //our output carries the token

    assign o_tok = ((o[9:8] == CTRL_IDLE) || (o[9:8] == CTRL_START)) && o[7];
    assign regen = TOKEN_REGEN && (device_addr == 7'd0) &&
                   (notok_q >= 8'((REGEN_CYCLES > 255) ? 255 : REGEN_CYCLES));

    logic       work;                    //something waiting to be sent
    logic       tok_here;                //token usable this clk (input idle)
    logic       start_tx;
    rsp_t       sel;                     //packet chosen at start_tx
    logic       sel_from_q, sel_from_core, sel_irq;
    logic [9:0] out_d;

    always_comb begin
        have_tok_d = have_tok_q;
        rel_tok_d  = rel_tok_q;
        tx_act_d   = tx_act_q;
        tx_pos_d   = tx_pos_q;
        tx_last_d  = tx_last_q;
        tx_cmd_d   = tx_cmd_q;
        tx_data_d  = tx_data_q;

        start_tx      = 1'b0;
        sel_from_q    = 1'b0;
        sel_from_core = 1'b0;
        sel_irq       = 1'b0;
        sel           = rspq[q_rd_q];
        irq_sent      = 1'b0;
        out_d         = IDLE_NO_TOKEN;

        work     = !q_empty || rsp_valid || irq_req;
        tok_here = 1'b0;

        if (tx_act_q) begin
            // ---------------- sending our own packet ----------------
            case (tx_pos_q)
                4'd1:    out_d = {CTRL_CONTINUE, 1'b0, device_addr};
                4'd2:    out_d = {(tx_last_q == 4'd2) ? CTRL_END : CTRL_CONTINUE, tx_cmd_q};
                default: begin
                    out_d     = {(tx_pos_q == tx_last_q) ? CTRL_END : CTRL_CONTINUE,
                                 tx_data_q[7:0]};
                    tx_data_d = {8'h00, tx_data_q[63:8]};
                end
            endcase
            if (tx_pos_q == tx_last_q) begin
                tx_act_d = 1'b0;
                if (!TOKEN_IN_START) rel_tok_d = 1'b1;
            end
            else tx_pos_d = tx_pos_q + 4'd1;

            //a token reaching us now is kept (should not happen, see asserts)
            if (in_idle_tok || in_start_tok) have_tok_d = 1'b1;
        end
        else if (!in_idle) begin
            // ---------------- a packet byte is passing by -----------
            if (cur_mine) begin
                out_d = IDLE_NO_TOKEN;                         //consume
                if (in_start_tok) have_tok_d = 1'b1;           //capture
            end
            else begin
                out_d = i;                               //forward
                if (in_start_tok && (work || have_tok_q)) begin
                    out_d[7]   = 1'b0;                         //capture
                    have_tok_d = 1'b1;
                end
            end
        end
        else begin
            // ---------------- input is Idle: output slot is free ----
            tok_here = have_tok_q || in_idle_tok || regen;
            if (tok_here && work && !rel_tok_q) begin
                start_tx   = 1'b1;
                have_tok_d = !TOKEN_IN_START;
            end
            else if (tok_here) begin
                out_d      = IDLE_TOKEN;                       //pass token on
                have_tok_d = 1'b0;
                rel_tok_d  = 1'b0;
            end
        end

        // ---------------- pick and start a packet ----------------
        if (start_tx) begin
            if (!q_empty) begin
                sel_from_q = 1'b1;
                sel        = rspq[q_rd_q];
            end
            else if (rsp_valid) begin
                sel_from_core = 1'b1;
                sel           = core_rsp;
            end
            else begin
                sel_irq  = 1'b1;
                irq_sent = 1'b1;
                sel      = rsp_t'{dest:INT_CTRL_ADDR, cmd:CMD_INT_REQ,
                                  aux:{1'b0, irq_cause}, data:64'd0};
            end
            out_d     = {CTRL_START, TOKEN_IN_START, sel.dest};
            tx_act_d  = 1'b1;
            tx_pos_d  = 4'd1;
            tx_last_d = (sel.cmd == CMD_READ_RSP) ? 4'd10 : 4'd2;
            tx_cmd_d  = {sel.cmd, sel.aux};
            tx_data_d = sel.data;
        end

        //queue control
        q_pop   = sel_from_q;
        q_push  = rsp_valid && !sel_from_core && (!q_full || q_pop);
        rsp_ack = sel_from_core || q_push;
    end

    // ========================================================================
    // 4. Flip-flops (synchronous reset, same as ring_router)
    // ========================================================================
    always_ff @(posedge clk) begin
        if (rst) begin
            o   <= IDLE_NO_TOKEN;
            rx_pos_q   <= 2'd0;
            rx_mine_q  <= 1'b0;
            src_q      <= '0;
            rsp_src_q  <= '0;
            have_tok_q <= (device_addr == 7'd0);   //device 0 starts the token
            notok_q    <= '0;
            rel_tok_q  <= 1'b0;
            tx_act_q   <= 1'b0;
            tx_pos_q   <= '0;
            tx_last_q  <= '0;
            tx_cmd_q   <= '0;
            tx_data_q  <= '0;
            q_rd_q     <= '0;
            q_wr_q     <= '0;
            q_cnt_q    <= '0;
        end
        else begin
            o   <= out_d;
            rx_pos_q   <= rx_pos_d;
            rx_mine_q  <= rx_mine_d;
            src_q      <= src_d;
            rsp_src_q  <= rsp_src_d;
            have_tok_q <= have_tok_d;
            if (in_idle_tok || in_start_tok || have_tok_q || tx_act_q || o_tok)
                notok_q <= '0;
            else if (notok_q != 8'hFF)
                notok_q <= notok_q + 8'd1;
            rel_tok_q  <= rel_tok_d;
            tx_act_q   <= tx_act_d;
            tx_pos_q   <= tx_pos_d;
            tx_last_q  <= tx_last_d;
            tx_cmd_q   <= tx_cmd_d;
            tx_data_q  <= tx_data_d;

            if (q_push) begin
                rspq[q_wr_q] <= core_rsp;
                q_wr_q       <= (q_wr_q == Q_LAST) ? '0 : q_wr_q + 1'b1;
            end
            if (q_pop)
                q_rd_q <= (q_rd_q == Q_LAST) ? '0 : q_rd_q + 1'b1;
            case ({q_push, q_pop})
                2'b10:   q_cnt_q <= q_cnt_q + 1'b1;
                2'b01:   q_cnt_q <= q_cnt_q - 1'b1;
                default: ;
            endcase
        end
    end

`ifndef SYNTHESIS
    // ------------------------------------------------------------------------
    // Debug trace: first 300 clocks after reset, only clocks with traffic.
    // Delete or set RBI_TRACE to 0 when done.
    // ------------------------------------------------------------------------
    localparam bit RBI_TRACE = 1'b0;   //set to 1'b1 to print a trace
    int dbg_cyc;
    always @(posedge clk) begin
        if (rst) dbg_cyc <= 0;
        else begin
            dbg_cyc <= dbg_cyc + 1;
            if (RBI_TRACE && dbg_cyc >= 125 && dbg_cyc < 600 && (i != 10'h000 || o != 10'h000 || have_tok_q))
                $display("RBI cyc=%0d t=%0t  i=%03h  o=%03h  have_tok=%b tx=%b rsp_valid=%b irq_req=%b regen=%b",
                         dbg_cyc, $time, i, o, have_tok_q, tx_act_q, rsp_valid, irq_req, regen);
        end
    end

    // ------------------------------------------------------------------------
    // Protocol checks (simulation only)
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (!rst) begin
            assert (!(tx_act_q && !in_idle && !cur_mine))
            else $error("%m: packet byte %h arrived while sending, it is lost", i);

            assert (!((tx_act_q || have_tok_q) && (in_idle_tok || in_start_tok)))
            else $error("%m: second token seen, i=%h", i);

            assert (!(rsp_valid && !rsp_ack && bus_end))
            else $error("%m: response queue full, a response will be lost");

            assert (!(in_start && i[6]))
            else $warning("%m: Start with address bit 6 set, i=%h", i);
        end
    end
`endif

endmodule
