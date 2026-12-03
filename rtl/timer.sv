// ============================================================================
// Timer Device = ringbus_interface + timer_counter
// Used by base_ring / group_ring / top_ring_bus. Same wiring as tb/dd.sv.
// ============================================================================
module timer #(parameter logic [6:0]ADDR=7'b0000000)
      ( input logic clk,
        input logic reset,
        input logic  [9:0] data_in,
        output logic [9:0] data_out
       );

    logic       bus_start, bus_wvalid, bus_end;
    logic [2:0] bus_cmd, rsp_cmd;
    logic [4:0] bus_reg, rsp_err;
    logic [7:0] bus_wdata;
    logic       rsp_valid, rsp_ack;
    logic [63:0]rsp_rdata;
    logic       irq_req, irq_sent;
    logic [3:0] irq_cause;
    logic       pulse0, pulse1;
    logic       ce;

    assign ce = 1'b0;          //no CE pin on this wrapper

    timer_counter tc (.clk(clk), .reset(reset), .ce(ce),
                      .bus_start(bus_start), .bus_cmd(bus_cmd), .bus_reg(bus_reg),
                      .bus_wvalid(bus_wvalid), .bus_wdata(bus_wdata), .bus_end(bus_end),
                      .rsp_valid(rsp_valid), .rsp_cmd(rsp_cmd), .rsp_err(rsp_err),
                      .rsp_rdata(rsp_rdata), .rsp_ack(rsp_ack),
                      .irq_req(irq_req), .irq_cause(irq_cause), .irq_sent(irq_sent),
                      .pulse0(pulse0), .pulse1(pulse1));

    ringbus_interface #(.REGEN_CYCLES(200))   //longer than a token lap on the full ring
                      rbi (.clk(clk), .rst(reset), .device_addr(ADDR),
                           .rsp_valid(rsp_valid), .rsp_cmd(rsp_cmd), .rsp_err(rsp_err),
                           .rsp_data(rsp_rdata), .irq_req(irq_req), .irq_cause(irq_cause),
                           .ce(ce), .pulse0(pulse0), .pulse1(pulse1),
                           .i(data_in),
                           .bus_start(bus_start), .bus_valid(bus_wvalid), .bus_end(bus_end),
                           .bus_cmd(bus_cmd), .bus_reg(bus_reg), .bus_wdata(bus_wdata),
                           .rsp_ack(rsp_ack), .irq_sent(irq_sent),
                           .o(data_out));

endmodule
