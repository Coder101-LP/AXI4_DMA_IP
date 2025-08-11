module DMA #(
    parameter DMA_WORD_SIZE = 32 ,
    parameter DMA_ADDR_SIZE = 32 ,
    parameter DMA_BURST_SIZE = 16 , 
    parameter AXI_STREAM_WORD_SIZE = 8 ,
) (

    input wire reset,
    input wire clock,

    /*
        TX DMA => Transmitting to Peripheral and reading from memory
        RX DMA => Receiving from Peripheral and writing to memory 
    */

    // AXI 4 Lite Slave Interface to set register 

    input wire [15:0] s_axi_awaddr,
    input wire s_axi_awvalid,
    output wire s_axi_awready,

    input wire [31:0] s_axi_wdata,
    input wire s_axi_wvalid,
    output wire s_axi_wready,

    output reg [1:0] s_axi_bresp,
    output reg s_axi_bvalid,
    input wire s_axi_bready,

    input wire [15:0] s_axi_araddr,
    input wire s_axi_arvalid,
    output wire s_axi_arready,

    output reg [31:0] s_axi_rdata,
    output reg [1:0] s_axi_rresp,
    output reg s_axi_rvalid,
    input wire s_axi_rready,

    // AXI 4 MASTER WRITE IF For RX DMA

    output reg  [dma_addr_bits-1:0] m_axi_awaddr,
    output reg  [7:0] m_axi_awlen,
    output reg  m_axi_awvalid,
    input wire m_axi_awready,

    output wire [DMA_WORD_SIZE-1:0] m_axi_wdata,
    output wire [DMA_WORD_SIZE/8-1:0] m_axi_wstrb,
    output reg  m_axi_wlast,
    output reg  m_axi_wvalid,
    input wire m_axi_wready,

    input wire [1:0] m_axi_bresp,
    input wire m_axi_bvalid,
    output wire m_axi_bready,

    // AXI 4 MASTER READ IF For TX DMA
    output reg  [dma_addr_bits-1:0] m_axi_araddr,
    output reg  [7:0] m_axi_arlen,
    output reg  m_axi_arvalid,
    input wire m_axi_arready,

    input wire [DMA_WORD_SIZE-1:0] m_axi_rdata,
    input wire m_axi_rlast,
    input wire [1:0] m_axi_rresp,
    input wire m_axi_rvalid,
    output wire m_axi_rready,

    // AXI STREAM TX CHANNEL 
    output wire [axis_word_bits-1:0] tx_axis_tdata,
    output wire [axis_word_bits/8-1:0] tx_axis_tkeep,
    output wire tx_axis_tvalid,
    input wire tx_axis_tready,
    output wire tx_axis_tlast,
    output wire tx_axis_tuser,

    // AXI STREAM RX CHANNEL
    input wire [axis_word_bits-1:0] rx_axis_tdata,
    input wire [axis_word_bits/8-1:0] rx_axis_tkeep,
    input wire rx_axis_tvalid,
    output wire rx_axis_tready,
    input wire rx_axis_tlast,
    input wire rx_axis_tuser,

    // MISC 
    output wire interrupt,


);



`define burst_size_log2 $clog2(burst_size)

`define dma_word_bytes (dma_word_bits / 8)
`define dma_word_log2 $clog2(`dma_word_bytes)

`define axis_word_bytes (axis_word_bits / 8)
`define axis_word_log2 $clog2(`axis_word_bytes)

`define pkt_addr_bits_range dma_addr_bits-1:0
`define pkt_size_bits_range 13:0

// ------ AXI LITE Slave Interface

`define pkt_ptr_max ((1 << pkt_ptr_bits) - 1)
`define min_burst (1 << (`burst_size_log2 - 1))

reg rd_req;
reg [1:0] wr_req;
reg [11:0] read_addr;
reg [11:0] write_addr;
reg [31:0] write_data;
wire [pkt_ptr_bits-1:0] read_pkt_no = read_addr[4+:pkt_ptr_bits];
wire [pkt_ptr_bits-1:0] write_pkt_no = write_addr[4+:pkt_ptr_bits];

assign s_axi_arready = !rd_req && !s_axi_rvalid;
assign s_axi_awready = !wr_req[0] && !s_axi_bvalid;
assign s_axi_wready = !wr_req[1] && !s_axi_bvalid;

reg [pkt_ptr_bits-1:0] rx_pkt_inp;
reg [pkt_ptr_bits-1:0] rx_pkt_out;
reg [`pkt_addr_bits_range] rx_addr[`pkt_ptr_max:0];
reg [`pkt_size_bits_range] rx_size[`pkt_ptr_max:0];
reg [`pkt_size_bits_range] rx_done[`pkt_ptr_max:0];
reg [1:0] rx_status[`pkt_ptr_max:0];

reg [pkt_ptr_bits-1:0] tx_pkt_inp;
reg [pkt_ptr_bits-1:0] tx_pkt_out;
reg [`pkt_addr_bits_range] tx_addr[`pkt_ptr_max:0];
reg [`pkt_size_bits_range] tx_size[`pkt_ptr_max:0];

reg rx_enable;
reg tx_enable;
reg rx_start;
reg tx_start;
reg rx_axis_start;
reg tx_axis_start;
reg rx_axis_stop;
reg rx_bad_frame;
reg tx_axis_stop;
reg rx_m_axi_stop;
reg tx_m_axi_stop;
reg rx_int;
reg tx_int;

reg [31:0] int_enable;
wire [31:0] int_status;

reg m_axi_rd_cyc;
reg m_axi_rd_err;
reg m_axi_wr_cyc;
reg m_axi_wr_err;

assign int_status = { tx_int, rx_int};
assign interrupt = (int_enable & int_status) != 0;

always @(posedge clock) begin
    if (reset) begin
        s_axi_rdata <= 0;
        s_axi_rresp <= 0;
        s_axi_rvalid <= 0;
        s_axi_bresp <= 0;
        s_axi_bvalid <= 0;
        rd_req <= 0;
        wr_req <= 0;
        read_addr <= 0;
        write_addr <= 0;
        write_data <= 0;
        rx_pkt_inp <= 0;
        rx_pkt_out <= 0;
        tx_pkt_inp <= 0;
        tx_pkt_out <= 0;
        rx_enable <= 0;
        tx_enable <= 0;
        rx_start <= 0;
        tx_start <= 0;
        int_enable <= 0;
    end else begin
        if (s_axi_arready && s_axi_arvalid) begin
            read_addr <= s_axi_araddr;
            rd_req <= 1;
        end

        if (s_axi_rvalid && s_axi_rready) begin
            s_axi_rvalid <= 0;
        end else if (!s_axi_rvalid && rd_req) begin
            s_axi_rdata <= 0;
            if (read_addr[11:10] == 0) begin
                case (read_addr[9:0])
                10'h000: s_axi_rdata <= status_vector;
                10'h004: s_axi_rdata <= { m_axi_rd_err, m_axi_rd_cyc, m_axi_wr_err, m_axi_wr_cyc, tx_start, rx_start };
                10'h008: s_axi_rdata <= int_enable;
                10'h00c: s_axi_rdata <= int_status;
                10'h010: s_axi_rdata <= rx_pkt_inp;
                10'h014: s_axi_rdata <= rx_pkt_out;
                10'h018: s_axi_rdata <= tx_pkt_inp;
                10'h01c: s_axi_rdata <= tx_pkt_out;
                10'h02c: begin
                  s_axi_rdata[15:10] <= dma_addr_bits;
                  s_axi_rdata[8:4] <= pkt_ptr_bits;
                  s_axi_rdata[3:0] <= `burst_size_log2;
                end
                endcase
            end else if (read_addr[11:10] == 2) begin
                case (read_addr[3:0])
                4'h00: s_axi_rdata <= rx_addr[read_pkt_no];
                4'h04: begin
                  s_axi_rdata[15:0] <= rx_size[read_pkt_no];
                  if (dma_addr_bits > 32) s_axi_rdata[31:16] <= rx_addr[read_pkt_no][dma_addr_bits-1:32];
                end
                4'h08: s_axi_rdata <= rx_done[read_pkt_no];
                4'h0c: s_axi_rdata <= rx_status[read_pkt_no];
                endcase
            end else if (read_addr[11:10] == 3) begin
                case (read_addr[3:0])
                4'h00: s_axi_rdata <= tx_addr[read_pkt_no];
                4'h04: begin
                  s_axi_rdata[15:0] <= tx_size[read_pkt_no];
                  if (dma_addr_bits > 32) s_axi_rdata[31:16] <= tx_addr[read_pkt_no][dma_addr_bits-1:32];
                end
                endcase
            end
            s_axi_rresp <= 0;
            s_axi_rvalid <= 1;
            rd_req <= 0;
        end

        if (s_axi_awready && s_axi_awvalid) begin
            write_addr <= s_axi_awaddr;
            wr_req[0] <= 1;
        end

        if (s_axi_wready && s_axi_wvalid) begin
            write_data <= s_axi_wdata;
            wr_req[1] <= 1;
        end

        if (s_axi_bvalid && s_axi_bready) begin
            s_axi_bvalid <= 0;
        end else if (!s_axi_bvalid && wr_req == 2'b11) begin
            if (write_addr[11:10] == 0) begin
                case (write_addr[9:0])
                10'h008: int_enable <= write_data;
                10'h00c: begin rx_int <= write_data[16]; tx_int <= write_data[17]; end
                10'h010: rx_pkt_inp <= write_data;
                10'h014: if (!rx_enable) rx_pkt_out <= write_data;
                10'h018: tx_pkt_inp <= write_data;
                10'h01c: if (!tx_enable) tx_pkt_out <= write_data;
                10'h020: begin rx_enable <= write_data[0]; tx_enable <= write_data[1]; mdio_reset_reg <= write_data[2]; end
                endcase
            end else if (write_addr[11:10] == 2) begin
                case (write_addr[3:0])
                4'h00: rx_addr[write_pkt_no] <= write_data;
                4'h04: begin
                  rx_size[write_pkt_no] <= write_data;
                  if (dma_addr_bits > 32) rx_addr[write_pkt_no][dma_addr_bits-1:32] <= write_data[31:16];
                end
                endcase
            end else if (write_addr[11:10] == 3) begin
                case (write_addr[3:0])
                4'h00: tx_addr[write_pkt_no] <= write_data;
                4'h04: begin
                  tx_size[write_pkt_no] <= write_data;
                  if (dma_addr_bits > 32) tx_addr[write_pkt_no][dma_addr_bits-1:32] <= write_data[31:16];
                end
                endcase
            end
            s_axi_bresp <= 0;
            s_axi_bvalid <= 1;
            wr_req <= 0;
        end
        if (rx_enable && !rx_start && !rx_axis_stop && !rx_m_axi_stop && rx_pkt_inp != rx_pkt_out && rx_axis_tvalid) begin
            rx_start <= 1;
        end else if (rx_start && rx_axis_stop && rx_m_axi_stop) begin
            rx_start <= 0;
            rx_pkt_out <= rx_pkt_out + 1;
            rx_int <= 1;
        end
        if (tx_enable && !tx_start && !tx_axis_stop && !tx_m_axi_stop && tx_pkt_inp != tx_pkt_out && tx_axis_tready) begin
            tx_start <= 1;
        end else if (tx_start && tx_axis_stop && tx_m_axi_stop) begin
            tx_start <= 0;
            tx_pkt_out <= tx_pkt_out + 1;
            tx_int <= 1;
        end
    end
end


    ////////////////////////////////// TX MASTER IF ////////////////////////

    reg  [DMA_WORD_SIZE-1:0] tx_dma_buf [(1 << `buffer_size_log2) - 1 : 0];
    reg  [DMA_WORD_SIZE-1:0] tx_burst_head;
    reg  [`buffer_size_log2-1:0] tx_burst_inp;
    reg  [`buffer_size_log2-1:0] tx_burst_out;
    reg  tx_burst_tail;

    wire [`buffer_size_log2-1:0] tx_burst_inp_next = tx_burst_inp + 1;
    wire [`buffer_size_log2-1:0] tx_burst_out_next = tx_burst_out + 1;
    wire [`buffer_size_log2-1:0] tx_burst_free_len = tx_burst_out - tx_burst_inp_next; 

    reg  [`pkt_addr_bits_range] tx_pkt_addr;        // Starting address of packet to be transmitted
    reg  [`pkt_size_bits_range] tx_pkt_size;        // Size to be transmitted
    reg  [`pkt_size_bits_range] tx_pkt_offs;        // Offset to be added to starting packet adddress
    reg  [`pkt_size_bits_range] tx_word_left;       // Words left to be transmitted
    reg  [`dma_word_log2-1:0]   tx_axis_byte_offs;    // Byte offsets within the axi stream word.

    // This is used to identify the second last byte of the final word , so as to assert tlast on the last one.
    wire [`dma_word_log2-1:0] tx_axis_byte_last = (tx_pkt_size[`dma_word_log2-1:0] - `axis_word_bytes) & ~(`axis_word_bytes - 1);
    wire [`dma_word_log2-1:0] tx_axis_byte_shift = tx_pkt_addr[`dma_word_log2-1:0]; // To read unaligned addresses 

    wire [`pkt_addr_bits_range] tx_burst_araddr = (tx_pkt_addr + tx_pkt_offs) & ~(`dma_word_bytes - 1);
    wire [`buffer_size_log2-1:0] tx_burst_arlen = (tx_word_left >= tx_burst_free_len ? tx_burst_free_len : tx_word_left) - 1;


    assign m_axi_rready = m_axi_rd_cyc;
    assign tx_axis_tuser = 0;
    assign tx_axis_tdata = tx_dma_buf[tx_burst_out][tx_axis_byte_offs*8+:axis_word_bits]; // We send out the data byte by byte , not word by word
    // As soon as we have one word read , we can start transferring it out.
    assign tx_axis_tvalid = tx_burst_inp != tx_burst_out;
    // Apparently tkeep is only sent for last word , 
    assign tx_axis_tkeep = tx_axis_tlast && tx_pkt_size[`dma_word_log2-1:0] != 0 ? ~(~0 << tx_pkt_size[`dma_word_log2-1:0]) : ~0;
    // Axi read is complete , tails are taken care of , reading the last word and reached the last byte on last word.
    assign tx_axis_tlast = tx_m_axi_stop && !tx_burst_tail && (tx_burst_out_next == tx_burst_inp) && (tx_axis_byte_offs == tx_axis_byte_last);

always @(posedge clock) begin

    if (reset) begin
        m_axi_rd_cyc <= 0;
        m_axi_rd_err <= 0;
        m_axi_arvalid <= 0;
        tx_burst_inp <= 0;
        tx_burst_out <= 0;
        tx_axis_start <= 0;
        tx_axis_stop <= 0;
        tx_m_axi_stop <= 0;
        tx_burst_tail <= 0;
    end else if (!tx_start) begin       // tx_start is an internal register set by processor , Once it is set 
        tx_burst_inp <= 0;              // we wont ever enter this block
        tx_burst_out <= 0;
        tx_axis_start <= 0;
        tx_axis_stop <= 0;
        tx_m_axi_stop <= 0;
    end else if (!tx_axis_start) begin      //Once Tx is started , we need a one time initialisation of lot of values
        tx_axis_byte_offs <= 0;
        tx_axis_start <= 1;
        tx_burst_tail <= 0;
        tx_pkt_addr <= tx_addr[tx_pkt_out];     //Address to be transmitted , so this becomes the araddr because that packet has to be read first.
        tx_pkt_size <= tx_size[tx_pkt_out];     //Number of bytes to be transferred Size to be transmitted , this is used to compute tx_word_left , which becomes arlen
        tx_pkt_offs <= 0;
        //Computes the number of words left , this is a good round up trick used to handle unaligned accesses.
        tx_word_left <= (tx_size[tx_pkt_out] + tx_addr[tx_pkt_out][`dma_word_log2-1:0] + (`dma_word_bytes - 1)) >> `dma_word_log2;
        m_axi_rd_err <= 0;
    end else begin  // This where the always block work post initialisation.

        // This is the part that handles data sending out(Actual Tx ing with the data read)
        if (tx_axis_tvalid && tx_axis_tready) begin
            tx_axis_byte_offs <= tx_axis_byte_offs + `axis_word_bytes; // To send out the next byte 
            if (tx_axis_tlast) begin
                tx_burst_out <= tx_burst_out_next;
                tx_axis_stop <= 1;
            end else if (tx_axis_byte_offs == `dma_word_bytes - `axis_word_bytes) begin
                tx_burst_out <= tx_burst_out_next; // Once all bytes in a word are sent , we move to next word.
            end
        end


        if (m_axi_rd_cyc) begin

            if (m_axi_arvalid && m_axi_arready) begin   //Initial address is sent , valid is pulsed once
                m_axi_arvalid <= 0;
            end

            if (m_axi_rvalid && m_axi_rready) begin     //Initiate read and wait for rvalid

                if (tx_axis_byte_shift == 0) begin
                    tx_dma_buf[tx_burst_inp] <= m_axi_rdata;      //Take in the data and store it in buffer 
                    tx_burst_inp <= tx_burst_inp_next;              //Update pointer
                end else begin
                    tx_burst_head <= m_axi_rdata >> tx_axis_byte_shift*8;
                    if (((tx_pkt_size - 1) & (`dma_word_bytes - 1)) < `dma_word_bytes - tx_axis_byte_shift) tx_burst_tail <= 1; //Confusion
                    if (tx_pkt_offs != 0) begin
                        tx_dma_buf[tx_burst_inp] <= tx_burst_head | (m_axi_rdata << (`dma_word_bytes - tx_axis_byte_shift)*8);
                        tx_burst_inp <= tx_burst_inp_next;
                    end
                end

                tx_word_left <= tx_word_left - 1;   //Words left to be read 

                if (tx_word_left <= 1) begin        //End condition checking
                    tx_m_axi_stop <= 1;             //This is used to turn on tlast as well as some other clean up duty
                    tx_pkt_offs <= tx_pkt_size;
                end else if (tx_pkt_offs == 0) begin //For the first time we read the number of bytes in the first word
                    tx_pkt_offs[`dma_word_log2:0] <= `dma_word_bytes - tx_pkt_addr[`dma_word_log2-1:0];
                end else begin
                    tx_pkt_offs <= tx_pkt_offs + `dma_word_bytes;
                end

                if (m_axi_rlast) m_axi_rd_cyc <= 0;     //whenever we get rlast , we turn off read operation , breaks out of here.
                if (m_axi_rresp) m_axi_rd_err <= 1;

            end
        end else if (tx_m_axi_stop) begin       // Entered if all the words are receieved 
            if (tx_burst_tail && tx_burst_free_len != 0) begin  // tail element handling
                tx_dma_buf[tx_burst_inp] <= tx_burst_head;
                tx_burst_inp <= tx_burst_inp_next;
                tx_burst_tail <= 0;
            end
        end else if (tx_word_left >= `min_burst && tx_burst_free_len < `min_burst) begin //This is to ensure that we only start read once there is enough space in the buffer.
            // wait for more free space
        end else if (tx_burst_free_len != 0) begin // This happens at an initialisation stage 
            m_axi_rd_cyc <= 1;                      //We start the read axi 
            m_axi_araddr <= tx_burst_araddr;        //We set the starting base address
            m_axi_arlen <= tx_burst_arlen;        //We set the burst length 
            m_axi_arvalid <= 1;
        end
    end
end


    ////////////////////////////////// RX MASTER IF ////////////////////////

reg [`burst_size_log2-1:0] m_axi_wcnt;      //Words written to memory which is received by DMA 
reg rx_m_axi_stop0;                     
wire rx_m_axi_last;
wire rx_word_last;

reg  [dma_word_bits-1:0] rx_burst_buf [(1 << `burst_size_log2) - 1 : 0];
reg  [`burst_size_log2-1:0] rx_burst_inp;
reg  [`burst_size_log2-1:0] rx_burst_out;
reg  [`dma_word_log2-1:0] rx_axis_byte_offs;        
reg  [`dma_word_log2-1:0] rx_axis_byte_shift;
reg  [`axis_word_bytes-1:0] rx_axis_keep;   //keep indicates whether or not to keep the received byte.This stores the input tkeep value.

wire [`burst_size_log2-1:0] rx_burst_inp_next = rx_burst_inp + 1;
wire [`burst_size_log2-1:0] rx_burst_out_next = rx_burst_out + 1;
wire [`burst_size_log2-1:0] rx_burst_data_len = rx_burst_inp - rx_burst_out;

// Find highest set bit in rx_axis_keep
wire [`axis_word_log2:0] rx_axis_keep_stage [0:`axis_word_bytes];
assign rx_axis_keep_stage[0] = 0;
generate genvar i;
    for (i = 0; i < `axis_word_bytes; i = i + 1) begin
        assign rx_axis_keep_stage[i + 1] = rx_axis_keep[i] ? i + 1 : rx_axis_keep_stage[i];
    end
endgenerate
//We get a count of how many bytes to keep amidst the incoming word. Why we add byte shift is still confusing?
wire [`axis_word_log2:0] rx_axis_keep_cnt = rx_axis_keep_stage[`axis_word_bytes] + rx_axis_byte_shift;

reg  [`pkt_addr_bits_range] rx_pkt_addr;    //The destination address to be written to
reg  [`pkt_size_bits_range] rx_word_left;   //The number of words left to be written = floor(size + byteOffset + 3)
wire [`pkt_size_bits_range] rx_size_al;
reg  [`dma_word_bytes-1:0] rx_wstrb;
reg  [`dma_word_bytes-1:0] rx_wstrb_last;
reg  [dma_word_bits-1:0] rx_burst_tail;

wire rx_burst_1p = rx_axis_byte_shift != 0 && rx_axis_stop && rx_axis_keep_cnt > `dma_word_bytes; // Is zero

assign rx_size_al = rx_size[rx_pkt_out] + rx_addr[rx_pkt_out][`dma_word_log2-1:0]; //total number of bytes to be received, adjusted for unaligned start addresses.
assign rx_word_last = rx_word_left <= 1;    
assign m_axi_bready = m_axi_wr_cyc && !m_axi_wvalid;    // Once we have completed the data transfer , we make it high.

// With byte shift , the data to be written is always tail (right shifted to LSB [comes from the previous word] 
// along with that data shifted to the left to MSB[comes from the current word])
assign m_axi_wdata = rx_axis_byte_shift == 0 ? rx_burst_buf[rx_burst_out] : rx_burst_tail | (rx_burst_buf[rx_burst_out] << rx_axis_byte_shift*8);

assign m_axi_wstrb = rx_wstrb & (rx_word_last ? rx_wstrb_last : ~0);

assign rx_m_axi_last = rx_axis_stop && (rx_burst_1p ? rx_burst_out == rx_burst_inp : rx_burst_out_next == rx_burst_inp);
assign rx_axis_tready = rx_axis_start && !rx_axis_stop && (rx_burst_inp_next != rx_burst_out || rx_m_axi_stop);

wire [`pkt_addr_bits_range] rx_burst_awaddr = rx_pkt_addr & ~(`dma_word_bytes - 1);
wire [`burst_size_log2-1:0] rx_burst_awlen = rx_word_left >= rx_burst_data_len ? rx_burst_data_len : rx_word_left;

wire [`burst_size_log2-1:0] rx_burst_awlen1p = rx_burst_1p ? rx_burst_awlen : rx_burst_awlen - 1;

always @(posedge clock) begin
    // RX DMA
    if (reset) begin
        m_axi_wr_cyc <= 0;
        m_axi_wr_err <= 0;
        m_axi_awvalid <= 0;
        m_axi_wvalid <= 0;
        rx_m_axi_stop0 <= 0;
        rx_m_axi_stop <= 0;
        rx_burst_inp <= 0;
        rx_burst_out <= 0;
        rx_axis_start <= 0;
        rx_axis_stop <= 0;
        rx_bad_frame <= 0;
    end else if (!rx_start) begin
        rx_burst_inp <= 0;
        rx_burst_out <= 0;
        rx_axis_start <= 0;
        rx_axis_stop <= 0;
        rx_m_axi_stop0 <= 0;
        rx_m_axi_stop <= 0;
    end else if (!rx_axis_start) begin
        // Byte offset is used to write to un aligned addresses , by mimicking the scenario in RX_buffer
        rx_axis_byte_offs <= `axis_word_bytes > 1 ? 0 : rx_addr[rx_pkt_out][`dma_word_log2-1:0];
        rx_axis_start <= 1;         // We start the transfer 
        rx_done[rx_pkt_out] <= 0;   // Status Register 1
        rx_status[rx_pkt_out] <= 1; // Status Register 2
        rx_wstrb <= ~0 << rx_addr[rx_pkt_out][`dma_word_log2-1:0];  
        rx_wstrb_last <= ~(rx_size_al[`dma_word_log2-1:0] == 0 ? 0 : (~0 << (rx_size_al[`dma_word_log2-1:0])));
        rx_word_left <= (rx_size_al + (`dma_word_bytes - 1)) >> `dma_word_log2; // Compute the words left
        rx_axis_byte_shift <= `axis_word_bytes > 1 ? rx_addr[rx_pkt_out][`dma_word_log2-1:0] : 0;   //
        rx_pkt_addr <= rx_addr[rx_pkt_out];
        rx_burst_tail <= 0;
        rx_bad_frame <= 1;
        m_axi_wr_err <= 0;
    end else begin
        /*
            1) tready is kept high by our block , whenever it gets tvalid , it takes one byte of data and stores it
                appropriate location in the 32 bits available in one slot of RX Buffer.
            2) Byte offset goes from 0 to 3 and resets after that . Also input pointer is also updated.
            3) We get tlast after 1 packet (which is 4 bytes here) , this is our trigger to take in the tkeep data and tuser data
                Not sure about #3.
        */

        if (rx_axis_tvalid && rx_axis_tready) begin
            rx_burst_buf[rx_burst_inp][rx_axis_byte_offs*8+:axis_word_bits] <= rx_axis_tdata;
            if (rx_axis_tlast) begin
                rx_burst_inp <= rx_burst_inp_next;
                rx_axis_keep <= rx_axis_tkeep;
                rx_bad_frame <= rx_axis_tuser;
                rx_axis_stop <= 1;      // To turn of tready 
            end else if (rx_axis_byte_offs >= `dma_word_bytes - `axis_word_bytes) begin
                rx_axis_byte_offs <= 0;
                rx_burst_inp <= rx_burst_inp_next;
            end else begin
                rx_axis_byte_offs <= rx_axis_byte_offs + `axis_word_bytes;
            end
        end

        // This is the part that writes to the memory 
        if (m_axi_wr_cyc) begin

            if (m_axi_awvalid && m_axi_awready) begin
                m_axi_awvalid <= 0;
            end 
        // bvalid comes after the entire burst is written.
            if (m_axi_bvalid && m_axi_bready) begin
                m_axi_wr_cyc <= 0;
                if (m_axi_bresp) m_axi_wr_err <= 1;
                if (rx_m_axi_stop0) rx_m_axi_stop <= 1; // This goes high only after entire packet
                rx_done[rx_pkt_out] <= rx_pkt_addr - rx_addr[rx_pkt_out];
                rx_status[rx_pkt_out] <= { m_axi_wr_err, rx_bad_frame };
            end

            if (m_axi_wvalid && m_axi_wready) begin 
                // Once we get wready , we just do some tail managing and updating output pointer of RX_FIFO
                if (rx_burst_data_len != 0) begin
                    rx_burst_tail <= rx_burst_buf[rx_burst_out] >> (`dma_word_bytes - rx_axis_byte_shift)*8;
                    rx_burst_out <= rx_burst_out_next;
                end

                // We keep track of how many words were sent in the burst.
                if (m_axi_wlast) begin
                    m_axi_wvalid <= 0;
                    m_axi_wlast <= 0;
                end else begin
                    m_axi_wlast <= m_axi_wcnt + 1 == m_axi_awlen;
                    m_axi_wcnt <= m_axi_wcnt + 1;
                end

                // until last word , we keep on adding 4 to initial address , to compute the starting address of next burst.
                if (!rx_m_axi_last) rx_pkt_addr <= rx_burst_awaddr + `dma_word_bytes;
                else rx_pkt_addr <= rx_pkt_addr + rx_axis_byte_offs + rx_axis_keep_cnt - (rx_burst_1p ? `dma_word_bytes : 0);

                // Unclear 
                if (rx_m_axi_last || rx_word_last) begin
                    rx_m_axi_stop0 <= 1;
                    rx_wstrb <= 0;
                end else begin
                    rx_wstrb <= ((1 << `dma_word_bytes) - 1);
                end
                // Words left to be transmitted is reduced every cycle .
                rx_word_left <= rx_word_left - 1;
            end
        end else if (!rx_axis_stop && rx_burst_data_len < `min_burst) begin
            // wait for more data
        end else if ((rx_burst_data_len != 0 || rx_burst_1p) && !rx_m_axi_stop) begin
            m_axi_wcnt <= 0;    // We need this to keep track of how many words we sent , in order to issue wlast.
            m_axi_wr_cyc <= 1;
            m_axi_awaddr <= rx_burst_awaddr;
            m_axi_awlen <= rx_burst_awlen;
            m_axi_wlast <= rx_burst_awlen == 0;
            m_axi_awvalid <= 1;
            m_axi_wvalid <= 1;
        end
    end
end


endmodule