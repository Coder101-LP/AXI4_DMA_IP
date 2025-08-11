module DMA_RX #(
    parameter DMA_WORD_SIZE = 32 ,
    parameter DMA_ADDR_SIZE = 32 ,
    parameter DMA_BURST_SIZE = 16 , 
    parameter AXI_STREAM_WORD_SIZE = 8 ,
) (

    input wire reset,
    output wire reset,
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
    input wire [15:0]status_vector,


);

    `define buffer_size_log2 $clog2(DMA_BUFFER_SIZE)
    `define buffer_index_size $clog2((1<<dma_burst_size))
    `define dma_word_bytes DMA_WORD_SIZE/8
    `define dma_word_bytes_index $clog2(dma_word_byte)
    `define pkt_size_range 11:0 
    `define min_burst_size 8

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

// AXI burst cannot cross a 4KB boundary
wire [`burst_size_log2-1:0] rx_burst_awlen4k = ~rx_burst_awaddr[11:`dma_word_log2] >= rx_burst_awlen1p ? rx_burst_awlen1p : ~rx_burst_awaddr[`burst_size_log2+`dma_word_log2-1:`dma_word_log2];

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
            m_axi_awlen <= rx_burst_awlen4k;
            m_axi_wlast <= rx_burst_awlen4k == 0;
            m_axi_awvalid <= 1;
            m_axi_wvalid <= 1;
        end
    end
end

endmodule