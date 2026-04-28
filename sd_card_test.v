// =============================================================================
// SD Card Test - DE2i-150 - GHI DỮ LIỆU VÀO SECTOR 0 (CMD24 RAW WRITE)
// CẢNH BÁO: Quá trình này sẽ ghi đè lên Sector 0, làm mất định dạng FAT32.
// =============================================================================

module sd_card_test (
    input         CLOCK_50,
    output reg    SD_CLK,
    inout         SD_CMD,
    inout  [3:0]  SD_DAT,
    input  [3:0]  KEY,
    input  [17:0] SW,
    output [8:0]  LEDG,
    output [17:0] LEDR,
    output [6:0]  HEX0, HEX1, HEX2, HEX3, HEX4, HEX5, HEX6, HEX7
);

    wire sd_miso;
    reg  mosi_out, cs_out;
    
    // Gán 1 lần cho cụm SD_DAT để MISO hoạt động ổn định
    assign SD_DAT = {cs_out, 3'bzzz};
    assign sd_miso = SD_DAT[0];
    assign SD_CMD = mosi_out;

    // Reset & debounce KEY1 (Bấm để GHI)
    wire reset_n = KEY[0];
    reg [19:0] db1;
    reg key1_prev;
    always @(posedge CLOCK_50 or negedge reset_n) begin
        if (!reset_n) begin db1 <= 20'hFFFFF; key1_prev <= 1; end
        else begin db1 <= {db1[18:0], KEY[1]}; key1_prev <= &db1; end
    end
    wire key1_press = key1_prev & ~(&db1);

    // =========================================================================
    // Dữ liệu mẫu để ghi xuống thẻ (Lặp lại 16 ký tự này)
    // "HELLO FPGA! 2026"
    // =========================================================================
    wire [7:0] test_data [0:15];
    assign test_data[0]  = "H"; assign test_data[1]  = "E";
    assign test_data[2]  = "L"; assign test_data[3]  = "L";
    assign test_data[4]  = "O"; assign test_data[5]  = " ";
    assign test_data[6]  = "F"; assign test_data[7]  = "P";
    assign test_data[8]  = "G"; assign test_data[9]  = "A";
    assign test_data[10] = "!"; assign test_data[11] = " ";
    assign test_data[12] = "2"; assign test_data[13] = "0";
    assign test_data[14] = "2"; assign test_data[15] = "6";

    // =========================================================================
    // Clock ~200kHz an toàn tuyệt đối
    // =========================================================================
    reg        spi_clk_en;
    reg [7:0]  ck_cnt;
    always @(posedge CLOCK_50 or negedge reset_n) begin
        if (!reset_n) begin ck_cnt <= 0; SD_CLK <= 0; end 
        else if (spi_clk_en) begin
            if (ck_cnt >= 8'd124) begin ck_cnt <= 0; SD_CLK <= ~SD_CLK; end 
            else ck_cnt <= ck_cnt + 1'b1;
        end else begin ck_cnt <= 0; SD_CLK <= 0; end
    end
    reg sd_clk_d;
    always @(posedge CLOCK_50) sd_clk_d <= SD_CLK;
    wire clk_rise = SD_CLK & ~sd_clk_d;
    wire clk_fall = ~SD_CLK & sd_clk_d;

    // =========================================================================
    // SPI Engine
    // =========================================================================
    reg [7:0] tx_byte, rx_byte;
    reg xfer_go, xfer_done, xfer_busy;
    reg [7:0] sr_out, sr_in;
    reg [3:0] bcnt;
    
    always @(posedge CLOCK_50 or negedge reset_n) begin
        if (!reset_n) begin
            xfer_busy <= 0; xfer_done <= 0; bcnt <= 0; mosi_out <= 1'b1; rx_byte <= 8'hFF;
        end else begin
            xfer_done <= 0;
            if (bcnt == 0) begin
                mosi_out <= 1'b1;
                if (xfer_go && !xfer_busy) begin
                    xfer_busy <= 1; sr_out <= tx_byte; sr_in <= 0; bcnt <= 4'd8;
                end else xfer_busy <= 0;
            end else begin
                if (clk_fall) begin mosi_out <= sr_out[7]; sr_out <= {sr_out[6:0], 1'b1}; end
                if (clk_rise) begin
                    sr_in <= {sr_in[6:0], sd_miso};
                    bcnt <= bcnt - 1'b1;
                    if (bcnt == 4'd1) begin
                        rx_byte <= {sr_in[6:0], sd_miso};
                        xfer_done <= 1; xfer_busy <= 0; bcnt <= 0;
                    end
                end
            end
        end
    end

    // =========================================================================
    // RAW WRITE STATE MACHINE
    // =========================================================================
    localparam S_PWR=0, S_ST=1, S_C0=2, S_SND=3, S_R1=4, S_R7=5, S_DES=6, S_C0C=7, 
               S_C8=8, S_C8C=9, S_55=10, S_55C=11, S_A41=12, S_A41C=13, S_INIT_OK=14, 
               S_C24=15, S_C24C=16, S_WTOK=17, S_WDATA=18, S_WRESP=19, S_WBUSY=20, S_DONE=21, S_ERR=22;

    reg [4:0]  state, ret_state;
    reg [19:0] wait_cnt;
    reg [15:0] counter;
    reg [7:0]  response;
    reg [3:0]  err_code;
    reg        init_ok, write_ok;
    
    // Command packet
    reg [47:0] cmd_pkt;
    reg [2:0]  cmd_idx;
    reg        cmd_flag;
    reg [9:0]  rd_cnt;

    always @(posedge CLOCK_50 or negedge reset_n) begin
        if (!reset_n) begin
            state <= S_PWR; ret_state <= S_PWR; wait_cnt <= 0; counter <= 0;
            cs_out <= 1'b1; xfer_go <= 0; tx_byte <= 8'hFF; response <= 8'hFF;
            err_code <= 0; init_ok <= 0; write_ok <= 0; spi_clk_en <= 0; rd_cnt <= 0;
        end else begin
            xfer_go <= 0;
            case (state)
                S_PWR: begin       cs_out <= 1; spi_clk_en <= 0; if (wait_cnt >= 20'd999999) begin wait_cnt <= 0; spi_clk_en <= 1; state <= S_ST; end else wait_cnt <= wait_cnt + 1; end
                S_ST: begin        cs_out <= 1; if (!xfer_busy && !xfer_go) begin if (xfer_done||counter==0) begin if (counter<25) begin tx_byte<=8'hFF; xfer_go<=1; counter<=counter+1; end else begin state <= S_C0; counter<=0; end end end end
                S_C0: begin        cmd_pkt <= 48'h400000000095; cmd_idx <= 0; cmd_flag <= 1; counter <= 0; cs_out <= 0; ret_state <= S_C0C; state <= S_SND; end
                S_SND: begin       if (!xfer_busy && !xfer_go) begin if (xfer_done||cmd_flag) begin cmd_flag<=0; if (cmd_idx<6) begin tx_byte<=cmd_pkt[47:40]; cmd_pkt<={cmd_pkt[39:0],8'h00}; xfer_go<=1; cmd_idx<=cmd_idx+1; end else begin counter<=0; state<=S_R1; end end end end
                S_R1: begin        if (!xfer_busy && !xfer_go) begin if (xfer_done) begin if ((rx_byte[7]==0)||(rx_byte!=8'hFF)) begin response<=rx_byte; state<=ret_state; end else if (counter>=2000) begin err_code<=1; ret_state<=S_ERR; state<=S_DES; end end if (counter<2000) begin tx_byte<=8'hFF; xfer_go<=1; counter<=counter+1; end end end
                S_DES: begin       cs_out <= 1; if (!xfer_busy && !xfer_go) begin if (counter==0) begin tx_byte<=8'hFF; xfer_go<=1; counter<=1; end else if (xfer_done) begin counter<=0; state<=ret_state; end end end
                S_C0C: begin       if (response==8'h01) begin ret_state<=S_C8; state<=S_DES; end else begin err_code<=2; ret_state<=S_ERR; state<=S_DES; end end
                S_C8: begin        cmd_pkt <= 48'h48000001AA87; cmd_idx <= 0; cmd_flag <= 1; cs_out <= 0; ret_state <= S_C8C; state <= S_SND; end
                S_C8C: begin       counter <= 0; state <= S_R7; end
                S_R7: begin        if (!xfer_busy && !xfer_go) begin if (xfer_done||counter==0) begin if (counter<4) begin tx_byte<=8'hFF; xfer_go<=1; counter<=counter+1; end else begin counter<=0; ret_state<=S_55; state<=S_DES; end end end end
                S_55: begin        cmd_pkt <= 48'h770000000065; cmd_idx <= 0; cmd_flag <= 1; cs_out <= 0; ret_state <= S_55C; state <= S_SND; end
                S_55C: begin       if (response==8'h01||response==8'h00) begin ret_state<=S_A41; state<=S_DES; end else begin err_code<=3; ret_state<=S_ERR; state<=S_DES; end end
                S_A41: begin       cmd_pkt <= 48'h694000000077; cmd_idx <= 0; cmd_flag <= 1; cs_out <= 0; ret_state <= S_A41C; state <= S_SND; end
                S_A41C: begin      if (response==8'h00) begin init_ok <= 1; ret_state<=S_INIT_OK; state<=S_DES; end else begin ret_state<=S_55; state<=S_DES; end end
                
                // Đứng chờ KEY[1] để thực hiện Ghi Block
                S_INIT_OK: begin   cs_out <= 1; if (key1_press) state <= S_C24; end
                
                // GHI SECTOR 0 (CMD24)
                S_C24: begin       cmd_pkt <= 48'h5800000000FF; cmd_idx <= 0; cmd_flag <= 1; cs_out <= 0; ret_state <= S_C24C; state <= S_SND; end
                S_C24C: begin      if (response==8'h00) begin counter<=0; state<=S_WTOK; end else begin err_code<=6; ret_state<=S_ERR; state<=S_DES; end end
                
                // GỬI DATA TOKEN (0xFE)
                S_WTOK: begin      if (!xfer_busy && !xfer_go) begin if (counter==0) begin tx_byte<=8'hFF; xfer_go<=1; counter<=1; end else if (xfer_done && counter==1) begin tx_byte<=8'hFE; xfer_go<=1; counter<=2; end else if (xfer_done) begin rd_cnt<=0; state<=S_WDATA; end end end
                
                // GHI 512 BYTE DATA + 2 BYTE CRC
                S_WDATA: begin     if (!xfer_busy && !xfer_go) begin if (xfer_done || rd_cnt==0) begin if (rd_cnt<512) begin tx_byte<=test_data[rd_cnt[3:0]]; xfer_go<=1; rd_cnt<=rd_cnt+1; end else if (rd_cnt==512||rd_cnt==513) begin tx_byte<=8'hFF; xfer_go<=1; rd_cnt<=rd_cnt+1; end else begin counter<=0; state<=S_WRESP; end end end end
                
                // KIỂM TRA PHẢN HỒI (0x05 = CHẤP NHẬN)
                S_WRESP: begin     if (!xfer_busy && !xfer_go) begin if (xfer_done && counter>0) begin if ((rx_byte & 8'h1F)==8'h05) begin counter<=0; state<=S_WBUSY; end else if (counter>10) begin err_code<=7; ret_state<=S_ERR; state<=S_DES; end else begin tx_byte<=8'hFF; xfer_go<=1; counter<=counter+1; end end else if (counter==0) begin tx_byte<=8'hFF; xfer_go<=1; counter<=1; end end end
                
                // ĐỢI THẺ GHI VÀO FLASH (MISO KÉO LOW)
                S_WBUSY: begin     if (!xfer_busy && !xfer_go) begin if (xfer_done && counter>0) begin if (rx_byte==8'hFF) begin write_ok<=1; ret_state<=S_DONE; state<=S_DES; end else if (counter>=16'hFFFF) begin err_code<=8; ret_state<=S_ERR; state<=S_DES; end else begin tx_byte<=8'hFF; xfer_go<=1; counter<=counter+1; end end else if (counter==0) begin tx_byte<=8'hFF; xfer_go<=1; counter<=1; end end end
                
                S_DONE: begin      cs_out <= 1; end
                S_ERR: begin       cs_out <= 1; end
                default:           state <= S_PWR;
            endcase
        end
    end

    // =========================================================================
    // Displays
    // =========================================================================
    assign LEDG[0] = init_ok;      // Sáng: Đã nhận thẻ
    assign LEDG[1] = write_ok;     // Sáng: Đã GHI Sector 0 thành công!
    assign LEDG[2] = ~sd_miso;
    assign LEDG[3] = ~cs_out;
    assign LEDG[8:5] = state[3:0];
    
    function [6:0] h7;
        input [3:0] v;
        case (v)
            4'h0: h7=7'b1000000; 4'h1: h7=7'b1111001; 4'h2: h7=7'b0100100; 4'h3: h7=7'b0110000;
            4'h4: h7=7'b0011001; 4'h5: h7=7'b0010010; 4'h6: h7=7'b0000010; 4'h7: h7=7'b1111000;
            4'h8: h7=7'b0000000; 4'h9: h7=7'b0010000; 4'hA: h7=7'b0001000; 4'hB: h7=7'b0000011;
            4'hC: h7=7'b1000110; 4'hD: h7=7'b0100001; 4'hE: h7=7'b0000110; 4'hF: h7=7'b0001110;
        endcase
    endfunction
    
    assign HEX0 = h7(rx_byte[3:0]);
    assign HEX1 = h7(rx_byte[7:4]);
    assign HEX2 = 7'b1111111; // Off
    assign HEX3 = 7'b1111111; // Off
    assign HEX4 = h7(state[3:0]); // State
    assign HEX5 = h7(response[3:0]);
    assign HEX6 = h7({...rd_cnt[8:7], 2'b0}); // Process
    assign HEX7 = h7(err_code);

endmodule
