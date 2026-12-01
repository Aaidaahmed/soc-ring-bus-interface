
module ringbus_interface (
    input clk,
    input logic rst,
    input logic [6:0] device_addr,

    input logic rsp_valid,
    input logic [2:0] rsp_cmd,
    input logic [4:0] rsp_err,
    input logic [63:0] rsp_data,
    input logic irq_req,
    input logic [3:0] irq_cause,
    input logic ce,
    input logic pulse0, pulse1,
    input logic [9:0] i,

    output logic bus_start, bus_valid, bus_end,
    output logic [2:0] bus_cmd,
    output logic [4:0] bus_reg,
    output logic [7:0] bus_wdata,
    output logic rsp_ack,
    output logic irq_sent,
    output logic [9:0] o
);

    typedef enum logic [2:0] {
        IDLE, GET_SRC, GET_CMD, GET_DATA
    } packet_state;

    packet_state cs, ns;

    localparam logic [1:0] CTRL_IDLE     = 2'b00;
    localparam logic [1:0] CTRL_START    = 2'b01;
    localparam logic [1:0] CTRL_CONTINUE = 2'b10;
    localparam logic [1:0] CTRL_END      = 2'b11;

    logic [1:0] cc;
    assign cc = i[9:8];

    logic [6:0] dest_reg;
    logic [6:0] src_reg;
    logic is_destination;

    logic token_captured;
    logic token_pending;

    typedef enum logic [1:0] {
        TX_IDLE, TX_START, TX_SRC, TX_CMD
    } tx_state_t;

    tx_state_t tx_state;

    logic wants_token;
    logic capture_idle_token;
    logic capture_start_token;

    assign wants_token = rsp_valid || irq_req;

    // Device 0 generates the initial token.
    always_ff @(posedge clk) begin
        if (rst)
            token_pending <= (device_addr == 7'd0);
        else if (cc == CTRL_IDLE && i[7])
            token_pending <= 1'b0;
    end

    // Determine when this device captures an incoming token.
    assign capture_idle_token =
        (cs == IDLE) &&
        (cc == CTRL_IDLE) &&
        i[7] &&
        wants_token;

    assign capture_start_token =
        (cs == IDLE) &&
        (cc == CTRL_START) &&
        i[7] &&
        (i[6:0] == device_addr);

    always_ff @(posedge clk) begin
        if (rst)
            token_captured <= 1'b0;
        else if (tx_state == TX_CMD)
            token_captured <= 1'b0;
        else if (capture_idle_token || capture_start_token)
            token_captured <= 1'b1;
    end

    // WriteResponse transmitter.
    always_ff @(posedge clk) begin
        if (rst)
            tx_state <= TX_IDLE;
        else begin
            case (tx_state)
                TX_IDLE:
                    if (rsp_valid &&
                        rsp_cmd == 3'd3 &&
                        token_captured)
                        tx_state <= TX_START;

                TX_START: tx_state <= TX_SRC;
                TX_SRC:   tx_state <= TX_CMD;
                TX_CMD:   tx_state <= TX_IDLE;

                default:  tx_state <= TX_IDLE;
            endcase
        end
    end

    // Packet receiver FSM.
    always_comb begin
        ns = cs;

        case (cs)
            IDLE:
                if (cc == CTRL_START)
                    ns = GET_SRC;

            GET_SRC:
                if (cc == CTRL_CONTINUE)
                    ns = GET_CMD;
                else if (cc == CTRL_IDLE || cc == CTRL_START)
                    ns = IDLE;

            GET_CMD:
                if (cc == CTRL_CONTINUE)
                    ns = GET_DATA;
                else if (cc == CTRL_END ||
                         cc == CTRL_IDLE ||
                         cc == CTRL_START)
                    ns = IDLE;

            GET_DATA:
                if (cc == CTRL_END ||
                    cc == CTRL_IDLE ||
                    cc == CTRL_START)
                    ns = IDLE;

            default:
                ns = IDLE;
        endcase
    end

    always_ff @(posedge clk) begin
        if (rst)
            cs <= IDLE;
        else
            cs <= ns;
    end

    // Capture destination address.
    always_ff @(posedge clk) begin
        if (rst) begin
            dest_reg <= 7'b0;
            is_destination <= 1'b0;
        end
        else if (cs == IDLE && cc == CTRL_START) begin
            dest_reg <= i[6:0];
            is_destination <= (i[6:0] == device_addr);
        end
        else if ((cs == GET_CMD || cs == GET_DATA) &&
                 cc == CTRL_END) begin
            is_destination <= 1'b0;
        end
        else if ((cs == GET_SRC || cs == GET_CMD || cs == GET_DATA) &&
                 (cc == CTRL_IDLE || cc == CTRL_START)) begin
            is_destination <= 1'b0;
        end
    end

    // Capture source address.
    always_ff @(posedge clk) begin
        if (rst)
            src_reg <= 7'b0;
        else if (cs == GET_SRC &&
                 cc == CTRL_CONTINUE &&
                 is_destination)
            src_reg <= i[6:0];
    end

    // Notify timer when command/register byte arrives.
    always_ff @(posedge clk) begin
        if (rst)
            bus_start <= 1'b0;
        else
            bus_start <=
                (cs == GET_CMD) &&
                ((cc == CTRL_CONTINUE) || (cc == CTRL_END)) &&
                is_destination;
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            bus_cmd <= 3'b0;
            bus_reg <= 5'b0;
        end
        else if (cs == GET_CMD &&
                 (cc == CTRL_CONTINUE || cc == CTRL_END) &&
                 is_destination) begin
            bus_cmd <= i[7:5];
            bus_reg <= i[4:0];
        end
    end

    // Write data bytes.
    always_ff @(posedge clk) begin
        if (rst) begin
            bus_valid <= 1'b0;
            bus_wdata <= 8'b0;
        end
        else begin
            bus_valid <=
                (cs == GET_DATA) &&
                (cc == CTRL_CONTINUE || cc == CTRL_END) &&
                is_destination &&
                (bus_cmd == 3'b010);

            if (cs == GET_DATA &&
                (cc == CTRL_CONTINUE || cc == CTRL_END) &&
                is_destination &&
                bus_cmd == 3'b010)
                bus_wdata <= i[7:0];
        end
    end

    // End of request packet.
    always_ff @(posedge clk) begin
        if (rst)
            bus_end <= 1'b0;
        else
            bus_end <=
                (cs == GET_CMD || cs == GET_DATA) &&
                (cc == CTRL_END) &&
                is_destination;
    end

    // Transmit response acknowledgement.
    assign rsp_ack = (tx_state == TX_CMD);

    // Interrupt transmission is not implemented yet.
    assign irq_sent = 1'b0;

    // Ring bus output.
    always_comb begin
        o = 10'b0;

        case (tx_state)
            TX_START:
                o = {CTRL_START, 1'b1, src_reg};

            TX_SRC:
                o = {CTRL_CONTINUE, 1'b0, device_addr};

            TX_CMD:
                o = {CTRL_END, 3'd3, rsp_err};

            default: begin
                if (cc == CTRL_IDLE) begin
                    if (i[7] && wants_token)
                        o = {CTRL_IDLE, 8'h00};
                    else if (i[7])
                        o = i;
                    else if (token_pending)
                        o = {CTRL_IDLE, 8'h80};
                    else
                        o = i;
                end

                else if (cc == CTRL_START) begin
                    // Forward START packets for other devices unchanged.
                    if (i[6:0] != device_addr)
                        o = i;
                end

                else if (!is_destination) begin
                    o = i;
                end
            end
        endcase
    end

    // Debug display.
    always @(posedge clk) begin
        if (!rst && $time >= 120 && $time <= 3000) begin
            $display(
                "TIME=%0t ADDR=%h I=%03h O=%03h CC=%b CS=%0d DEST=%b PENDING=%b CAPTURED=%b RSP=%b TX=%0d",
                $time,
                device_addr,
                i,
                o,
                cc,
                cs,
                is_destination,
                token_pending,
                token_captured,
                rsp_valid,
                tx_state
            );
        end
    end

endmodule

