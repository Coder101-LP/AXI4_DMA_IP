
module DMA_TX #(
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

   // ------ AXI Master Interface, TX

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


endmodule