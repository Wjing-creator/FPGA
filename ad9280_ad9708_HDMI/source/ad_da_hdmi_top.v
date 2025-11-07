// ===============================================
// ad_da_hdmi_top.v  (Verilog-2001, synthesizable)
// - ADC 零中心化、AXI-Stream FFT 输入握手
// - 频谱前半段扫描最大峰 max_k（跳过 DC/Nyquist）
// - δ 插值暂关（避免变量除法），频率用 >>24 计算
// - UART 打印三行十目信息：PEAK / HARM(m=2) / NBHD
// ===============================================

module ad_da_hdmi_top(
   input    wire  clk_27M,
   input    wire  rst_n,
   output   wire  rstn_out,

   // HDMI config
   output   wire  iic_tx_scl,
   inout    wire  iic_tx_sda,
   output   wire  led_int,

   // AD/DA
   input    wire  [7:0] ad_data_in,
   output   wire        ad_clk,
   output   wire        da_clk,
   output   wire  [7:0] da_data_out,

   // HDMI video out
   output   wire        vout_hs,
   output   wire        vout_vs,
   output   wire        vout_de,
   output   wire        vout_clk,
   output   wire  [23:0] vout_data,

   // UART
   output   wire        uart_tx,
 // ====== 新增：TFT ST7789 SPI ======
   output   wire  lcd_cs,
   output   wire  lcd_dc,
   output   wire  lcd_scl,
   output   wire  lcd_sda,
   output   wire  lcd_rst,
   output   wire  lcd_blk,
   output  wire [4:0] debug_state  // 状态指示
);

  // -----------------------------------------------
  // 常量参数（先放顶部，兼容老解析器）
  // -----------------------------------------------
  localparam integer NFFT  = 1024;
  localparam integer HALF  = NFFT/2;      // 512
  localparam integer FS_HZ = 29700000;    // 采样时钟（按需修改为实际 ad_clk）
  localparam integer SCALE = 16384;       // 2^14（保留以便未来恢复 δ 插值）
  

  // -----------------------------------------------
  // 十进制显示函数（常数除法，避免变量除法）
  // 说明：把 function 放模块最前，避免 "Global declarations" 报错
  // -----------------------------------------------
  function [7:0] ascii_dec;
    input [3:0] val;
    begin ascii_dec = 8'h30 + val[3:0]; end
  endfunction

  // 3 位十进制、前导零
  function [23:0] dec3_zeropad;
    input [9:0] v;        // 0..999
    reg   [9:0] t;
    reg   [7:0] d2,d1,d0;
    begin
      t  = v;
      d2 = ascii_dec( t/10'd100 );
      t  = t%10'd100;
      d1 = ascii_dec( t/10'd10  );
      d0 = ascii_dec( t%10'd10  );
      dec3_zeropad = {d2,d1,d0};
    end
  endfunction

  // 5 位十进制，去前导零但至少留一位（输出 5 个 ASCII，前面用空格补）
  function [39:0] dec5_trim;
    input [15:0] v;       // 0..65535
    reg   [15:0] t;
    reg   [7:0] d4,d3,d2,d1,d0;
    begin
      t  = v;
      d4 = ascii_dec( t/16'd10000 );
      t  = t%16'd10000;
      d3 = ascii_dec( t/16'd1000  );
      t  = t%16'd1000;
      d2 = ascii_dec( t/16'd100   );
      t  = t%16'd100;
      d1 = ascii_dec( t/16'd10    );
      d0 = ascii_dec( t%16'd10    );
      if(d4!=8'h30)       dec5_trim = {d4,d3,d2,d1,d0};
      else if(d3!=8'h30)  dec5_trim = {8'h20,d3,d2,d1,d0};
      else if(d2!=8'h30)  dec5_trim = {8'h20,8'h20,d2,d1,d0};
      else if(d1!=8'h30)  dec5_trim = {8'h20,8'h20,8'h20,d1,d0};
      else                dec5_trim = {8'h20,8'h20,8'h20,8'h20,d0};
    end
  endfunction

  // -----------------------------------------------
  // 1) PLL & 时钟
  // -----------------------------------------------
  wire pll_lock;
  wire clk_118_8;
  wire clk_29_7;

  pll_adda u_pll_adda (
    .clkin1 (clk_27M),
    .lock   (pll_lock),
    .clkout0(clk_118_8),
    .clkout1(clk_29_7)
  );
  assign ad_clk  = clk_29_7;

  // HDMI 端口
  wire pix_clk;
  wire [7:0]  hdmi_r_out, hdmi_g_out, hdmi_b_out;
  wire        hdmi_vs_out, hdmi_hs_out, hdmi_de_out;
  wire [23:0] grid_data_out;
  wire        grid_vs_out, grid_hs_out, grid_de_out;
  assign vout_clk = pix_clk;

  // HDMI 基本图
  hdmi_test hdmi_color(
     .sys_clk   (clk_27M),
     .rstn_out  (rstn_out),
     .iic_tx_scl(iic_tx_scl),
     .iic_tx_sda(iic_tx_sda),
     .led_int   (led_int),
     .pix_clk   (pix_clk),
     .vs_out    (hdmi_vs_out),
     .hs_out    (hdmi_hs_out),
     .de_out    (hdmi_de_out),
     .r_out     (hdmi_r_out),
     .g_out     (hdmi_g_out),
     .b_out     (hdmi_b_out)
  );

  grid_display grid_display_1(
  	.rst_n  (rst_n),
  	.pclk   (pix_clk),
  	.i_hs   (hdmi_hs_out),
  	.i_vs   (hdmi_vs_out),
  	.i_de   (hdmi_de_out),
  	.i_data ({hdmi_r_out, hdmi_g_out, hdmi_b_out}),
  	.o_hs   (grid_hs_out),
  	.o_vs   (grid_vs_out),
  	.o_de   (grid_de_out),
  	.o_data (grid_data_out)
  );

  wav_display wav_display_1(
  	.rst_n       (rst_n),
  	.pclk        (pix_clk),
  	.wave_color  (24'hFF0000),
      .ad_clk      (ad_clk),
  	.ad_data_in  (ad_data_in),
  	.i_hs        (grid_hs_out),
  	.i_vs        (grid_vs_out),
  	.i_de        (grid_de_out),
  	.i_data      (grid_data_out),
  	.o_hs        (vout_hs),
  	.o_vs        (vout_vs),
  	.o_de        (vout_de),
  	.o_data      (vout_data)
  );

  // DA 输出
  ad9708_sin_wave u_dac(
     .clk     (clk_118_8),
     .rst_n   (rst_n),
     .da_clk  (da_clk),
     .da_data (da_data_out)
  );

     // -----------------------------------------------
  // 2) 等待稳定
  // -----------------------------------------------
  reg [19:0] stable_cnt = 20'd0;
  reg        sample_enable = 1'b0;
  always @(posedge ad_clk or negedge rst_n) begin
      if(!rst_n) begin
          stable_cnt    <= 20'd0;
          sample_enable <= 1'b0;
      end else if(!sample_enable) begin
          stable_cnt <= stable_cnt + 20'd1;
          if(stable_cnt == 20'd1_000_000) sample_enable <= 1'b1; // ~33ms
      end
  end




// ==================== TFT频谱数据连接 - 简单稳定版本 ====================
wire [959:0] tft_key_data;    // 10个关键频点 × 16位 = 160位
wire tft_data_valid;

// ==================== 修复的模拟频谱生成 ====================
function [15:0] extended_spectrum;
    input [5:0] display_bin;   // 显示柱状索引 (0-59)
    input [9:0] peak_bin;      // 检测到的主峰bin
    reg [5:0] mapped_peak;
    reg [5:0] dist;
    begin
        // 将实际peak_bin映射到显示范围(1-59)
        if (peak_bin < 1) 
            mapped_peak = 6'd1;    
        else if (peak_bin > 59) 
            mapped_peak = 6'd59;    
        else 
            mapped_peak = peak_bin[5:0];
        
        // 计算与峰值的距离
        if (display_bin > mapped_peak) 
            dist = display_bin - mapped_peak;
        else 
            dist = mapped_peak - display_bin;
        
        // 优化的衰减曲线 - 确保主峰突出
        case (dist)
            6'd0:  extended_spectrum = 16'd12000; // 主峰 - 最高
            6'd1:  extended_spectrum = 16'd4000;  // 相邻 - 快速衰减
            6'd2:  extended_spectrum = 16'd1500;  // 次相邻
            6'd3:  extended_spectrum = 16'd800;   // 距离3
            6'd4:  extended_spectrum = 16'd400;   // 距离4
            6'd5:  extended_spectrum = 16'd200;   // 距离5
            6'd6:  extended_spectrum = 16'd120;   // 距离6
            6'd7:  extended_spectrum = 16'd80;    // 距离7
            6'd8:  extended_spectrum = 16'd60;    // 距离8
            6'd9:  extended_spectrum = 16'd50;    // 距离9
            6'd10: extended_spectrum = 16'd45;    // 距离10
            6'd11: extended_spectrum = 16'd40;    // 距离11
            6'd12: extended_spectrum = 16'd35;    // 距离12
            default: extended_spectrum = 16'd30;  // 其他 - 很低的基底
        endcase
        
        // DC分量特殊处理
        if (display_bin == 6'd0) begin
            extended_spectrum = 16'd20;
        end
    end
endfunction

// 峰值稳定锁定逻辑
reg [9:0] stable_peak_bin = 10'd1;
reg [3:0] stability_counter = 4'd0;

always @(posedge ad_clk or negedge rst_n) begin
    if (!rst_n) begin
        stable_peak_bin <= 10'd1;
        stability_counter <= 4'd0;
    end else if (fft_frame_done) begin
        // 简单的峰值稳定检测
        if (max_k == stable_peak_bin) begin
            if (stability_counter < 4'd10) 
                stability_counter <= stability_counter + 4'd1;
        end else begin
            stability_counter <= 4'd0;
            stable_peak_bin <= max_k;
        end
        
        // 稳定后锁定峰值（避免跳动）
        if (stability_counter >= 4'd5) begin
            // 峰值已稳定，保持当前值
        end
    end
end

// 生成60个频点数据
generate
    genvar i;
    for (i = 0; i < 60; i = i + 1) begin : freq_bins
        assign tft_key_data[i*16 +: 16] = extended_spectrum(i[5:0], stable_peak_bin);
    end
endgenerate
// 数据有效信号：FFT帧完成时有效

assign tft_data_valid = fft_frame_done;

// 调试信号：在UART输出中添加峰值信息
//wire [23:0] stable_peak_ascii = dec3_zeropad({6'd0, stable_peak_bin});

// ==================== 新增：稳定幅值计算 ====================
reg [15:0] stable_max_mag = 16'd0;  // 稳定幅值
reg [3:0] mag_stability_counter = 4'd0;


always @(posedge ad_clk or negedge rst_n) begin
    if (!rst_n) begin
        stable_max_mag <= 16'd0;
        mag_stability_counter <= 4'd0;
    end else if (fft_frame_done) begin
        // 简单的幅值稳定检测
        if (max_mag == stable_max_mag) begin
            if (mag_stability_counter < 4'd10) 
                mag_stability_counter <= mag_stability_counter + 4'd1;
        end else begin
            mag_stability_counter <= 4'd0;
            stable_max_mag <= max_mag;
        end
    end
end

// ==================== 输出真实FFT峰值信息 ====================
wire [15:0] real_peak_magnitude = stable_max_mag;  // 真实幅值
wire [5:0]  real_peak_bin = stable_peak_bin[5:0];  // 真实bin位置


 // ==================== TFT驱动实例化 1028====================
tft_test_top u_tft_test (
    .clk            (clk_27M),
    .rstn           (rst_n),
    .lcd_scl        (lcd_scl),
    .lcd_sda        (lcd_sda),
    .lcd_cs         (lcd_cs),
    .lcd_dc         (lcd_dc),
    .lcd_rst        (lcd_rst),
    .lcd_blk        (lcd_blk),
    .debug_state    (debug_state),
 // ========== 新增FFT数据接口 ==========
    .fft_key_data   (tft_key_data),
    .fft_data_valid (tft_data_valid),
  // ========== 新增：真实FFT峰值信息 ==========
    .real_peak_magnitude (real_peak_magnitude),
    .real_peak_bin      (real_peak_bin)
);


  // -----------------------------------------------
  // 3) 采样 1024 点 + 零中心化 + 单缓冲重采
  // -----------------------------------------------
  reg [15:0] sample_ram [0:NFFT-1];
  reg [9:0]  wr_addr     = 10'd0;
  reg        frame_ready = 1'b0;
  reg        resample_req= 1'b0;   // 打印完后置 1，触发重采

  // 8bit 无符号 → 9bit 有符号 → 16bit
  wire signed [8:0]  adc_signed = {1'b0, ad_data_in} - 9'sd128;
  wire signed [15:0] adc_s16    = {{7{adc_signed[8]}}, adc_signed};

  always @(posedge ad_clk or negedge rst_n) begin
      if(!rst_n) begin
          wr_addr     <= 10'd0;
          frame_ready <= 1'b0;
      end else if(resample_req) begin
          frame_ready <= 1'b0;
          wr_addr     <= 10'd0;
      end else if(!frame_ready && sample_enable) begin
          sample_ram[wr_addr] <= adc_s16;
          wr_addr <= wr_addr + 10'd1;
          if(wr_addr == (NFFT-1)) frame_ready <= 1'b1;
      end
  end

  // -----------------------------------------------
  // 4) FFT 输入（AXI4S 握手）
  // -----------------------------------------------
  wire       s_axis_tready;
  reg  [9:0] rd_addr  = 10'd0;
  reg        sending  = 1'b0;
  reg        s_tvalid = 1'b0;
  reg        s_tlast  = 1'b0;
  reg [15:0] s_tdata;

  always @(posedge ad_clk or negedge rst_n) begin
    if(!rst_n) begin
      rd_addr  <= 10'd0;
      sending  <= 1'b0;
      s_tvalid <= 1'b0;
      s_tlast  <= 1'b0;
    end else begin
      if(frame_ready && !sending) begin
        sending  <= 1'b1;
        rd_addr  <= 10'd0;
        s_tvalid <= 1'b0;
        s_tlast  <= 1'b0;
      end else if(sending) begin
        if(!s_tvalid || (s_tvalid && s_axis_tready)) begin
          s_tdata  <= sample_ram[rd_addr];
          s_tvalid <= 1'b1;
          s_tlast  <= (rd_addr == (NFFT-1));
          if(s_axis_tready) begin
            if(rd_addr == (NFFT-1)) begin
              sending  <= 1'b0;
              s_tvalid <= 1'b0;
              s_tlast  <= 1'b0;
            end
            rd_addr <= rd_addr + 10'd1;
          end
        end
      end else begin
        s_tvalid <= 1'b0;
        s_tlast  <= 1'b0;
      end
    end
  end

  // -----------------------------------------------
  // 5) FFT IP
  // -----------------------------------------------
  wire [31:0] fft_out_data;
  wire [23:0] fft_out_user;
  wire        fft_out_valid, fft_out_last;

  reg [3:0] cfg_cnt;
  always @(posedge ad_clk or negedge rst_n)
      if(!rst_n) cfg_cnt <= 4'd0;
      else if(cfg_cnt != 4'd15) cfg_cnt <= cfg_cnt + 4'd1;
  wire i_axi4s_cfg_tvalid = (cfg_cnt == 4'd1);
  wire i_axi4s_cfg_tdata  = 1'b1;

  wave_fft u_fft (
    // s_axis in
    .i_axi4s_data_tdata  (s_tdata),
    .i_axi4s_data_tvalid (s_tvalid),
    .i_axi4s_data_tlast  (s_tlast),
    .o_axi4s_data_tready (s_axis_tready),
    // cfg
    .i_axi4s_cfg_tdata   (i_axi4s_cfg_tdata),
    .i_axi4s_cfg_tvalid  (i_axi4s_cfg_tvalid),
    .i_aclk              (ad_clk),
    // m_axis out
    .o_axi4s_data_tdata  (fft_out_data),
    .o_axi4s_data_tvalid (fft_out_valid),
    .o_axi4s_data_tlast  (fft_out_last),
    .o_axi4s_data_tuser  (fft_out_user)
  );

                            // -----------------------------------------------
                            // 平滑锁定：防止BlkExp跳动 ±1
                            // -----------------------------------------------
                            reg [4:0] blk_exp_latched;
                            reg [4:0] blk_exp_last;
                            
                            always @(posedge ad_clk or negedge rst_n) begin
                                if(!rst_n) begin
                                    blk_exp_latched <= 5'd0;
                                    blk_exp_last    <= 5'd0;
                                end
                                else if(fft_out_valid && bin_idx == 10'd0) begin
                                    // 本帧新指数
                                    blk_exp_last <= fft_out_user[4:0];
                            
                                    // 若变化在 ±1 范围内，保持不变
                                    if ((fft_out_user[4:0] > blk_exp_latched + 1) ||
                                        (fft_out_user[4:0] + 1 < blk_exp_latched))
                                        blk_exp_latched <= fft_out_user[4:0];
                                    // 否则保持当前值
                                end
end



// -----------------------------------------------
// -----------------------------------------------
// -----------------------------------------------
// 6) 修复幅值计算 + 全局主峰扫描
// -----------------------------------------------
wire signed [15:0] re_s = fft_out_data[31:16];
wire signed [15:0] im_s = fft_out_data[15:0];

                // 根据 Blk_Exp 反向补偿（左移，恢复原幅值）
                // 扩展到 24 位以避免移位溢出
                wire signed [23:0] re_scaled = $signed(re_s) <<< blk_exp_latched;
                wire signed [23:0] im_scaled = $signed(im_s) <<< blk_exp_latched;

//// 恢复正确的幅值近似计算
//wire [15:0] abs_re = (re_s[15]) ? (~re_s + 1'b1) : re_s;
//wire [15:0] abs_im = (im_s[15]) ? (~im_s + 1'b1) : im_s;

                               // ================== 改进版：减少右移位数，使幅值放大 ==================
                // re_scaled / im_scaled 是 24 位补偿后的数据
                // [23:4] 表示取高位16位，相当于右移4位（除以16）
                wire [15:0] abs_re = (re_scaled[23]) ? (~re_scaled[23:1] + 1'b1) : re_scaled[23:1];
                wire [15:0] abs_im = (im_scaled[23]) ? (~im_scaled[23:1] + 1'b1) : im_scaled[23:1];
                


// 使用 |re| + |im|/2 近似，但修复可能的溢出
wire [16:0] mag_temp = {1'b0, abs_re} + {1'b0, abs_im[15:1]}; // abs_im >> 1
wire [15:0] mag_safe = mag_temp[15:0]; // 直接截断，不限制最大值

reg  [15:0] mag_ram   [0:NFFT-1];
reg  [9:0]  mag_wr    = 10'd0;
reg  [9:0]  bin_idx   = 10'd0;
reg  [15:0] max_mag   = 16'd0;
reg  [9:0]  max_k     = 10'd0;
reg         fft_frame_done = 1'b0;

always @(posedge ad_clk or negedge rst_n) begin
  if(!rst_n) begin
    mag_wr         <= 10'd0;
    bin_idx        <= 10'd0;
    max_mag        <= 16'd0;
    max_k          <= 10'd0;
    fft_frame_done <= 1'b0;
  end else begin
    fft_frame_done <= 1'b0;
    if(fft_out_valid) begin
      mag_ram[mag_wr] <= mag_safe;
      mag_wr  <= mag_wr + 10'd1;

      if (bin_idx > 10'd0 && bin_idx < HALF) begin
        if(mag_safe > max_mag) begin
          max_mag <= mag_safe;
          max_k   <= bin_idx;
        end
      end

      if(fft_out_last) begin
        mag_wr         <= 10'd0;
        bin_idx        <= 10'd0;
        fft_frame_done <= 1'b1;
      end else begin
        bin_idx <= bin_idx + 10'd1;
      end
    end
  end
end


  // -----------------------------------------------
  // 7) δ 暂置 0（避免变量除法）
  // -----------------------------------------------
  wire signed [15:0] delta_q14 = 16'sd0;  // 将来可恢复抛物线插值

  // -----------------------------------------------
  // 8) 频率换算：f_Hz = (k_q14*Fs) >> 24
  // -----------------------------------------------
  wire [29:0] k_q14  = {max_k,14'd0} + {{16{delta_q14[15]}}, delta_q14};
  wire [63:0] num_f  = (64'd0 | k_q14) * FS_HZ;
  wire [31:0] f_Hz   = num_f >> 24;

  // kHz 整数与 3 位小数（常数除法）
  wire [31:0] f_kHz       = f_Hz / 32'd1000;
  wire [9:0]  f_kHz_frac  = f_Hz % 32'd1000;

  // m=2 谐波（±1 邻域取最大）
  wire [9:0]  k2_raw = (max_k<<1);
  wire [9:0]  k2     = (k2_raw >= HALF) ? (HALF-1) : k2_raw;

  wire [15:0] k2m1 = (k2>0)           ? mag_ram[k2-1] : mag_ram[k2];
  wire [15:0] k2p1 = (k2<(NFFT-1))    ? mag_ram[k2+1] : mag_ram[k2];
  wire [15:0] h2_m = (k2m1 > mag_ram[k2]) ?
                        ((k2m1 > k2p1) ? k2m1 : k2p1) :
                        ((mag_ram[k2] > k2p1) ? mag_ram[k2] : k2p1);

  // f2 近似（不插值）
  wire [63:0] num_f2  = (64'd0 | {k2,14'd0}) * FS_HZ;
  wire [31:0] f2_Hz   = num_f2 >> 24;
  wire [31:0] f2_kHz  = f2_Hz / 32'd1000;
  wire [9:0]  f2_kHz_frac = f2_Hz % 32'd1000;

  // 邻域值
  wire [15:0] m1 = (max_k>0)           ? mag_ram[max_k-1] : mag_ram[max_k];
  wire [15:0] m2 =                      mag_ram[max_k];
  wire [15:0] m3 = (max_k<(NFFT-1))    ? mag_ram[max_k+1] : mag_ram[max_k];

  // -----------------------------------------------
// 9) UART 三行输出（十进制）
// -----------------------------------------------
reg  [7:0]  uart_tx_data;
reg  [15:0] uart_div_cnt;
wire        uart_tx_busy;
wire        uart_tx_pluse;

// 形成"发送节拍"，并在空闲时打一字节
always @(posedge ad_clk or negedge rst_n) begin
    if(!rst_n) uart_div_cnt <= 16'd0;
    else if(uart_div_cnt == 16'd10000) uart_div_cnt <= 16'd0;
    else uart_div_cnt <= uart_div_cnt + 16'd1;
end
assign uart_tx_pluse = (!uart_tx_busy && (uart_div_cnt == 16'd0));

uart_tx #(.BPS_NUM (16'd258)) u_uart_tx (
    .clk      (ad_clk),
    .tx_data  (uart_tx_data),
    .tx_pluse (uart_tx_pluse),
    .uart_tx  (uart_tx),
    .tx_busy  (uart_tx_busy)
);

// 组装十进制 ASCII
wire [23:0] k3_ascii      = dec3_zeropad( {6'd0,max_k} );
wire [23:0] k2_ascii      = dec3_zeropad( {6'd0,k2} );

wire [39:0] mag_ascii     = dec5_trim(max_mag);
wire [39:0] h2mag_ascii   = dec5_trim(h2_m);

wire [39:0] f_kHz_int_ascii = dec5_trim( (f_kHz>32'd65535) ? 16'd65535 : f_kHz[15:0] );
wire [39:0] f2_kHz_int_ascii= dec5_trim( (f2_kHz>32'd65535)? 16'd65535 : f2_kHz[15:0] );

wire [23:0] f_frac_ascii  = dec3_zeropad( f_kHz_frac );
wire [23:0] f2_frac_ascii = dec3_zeropad( f2_kHz_frac );

wire [23:0] nb_km1_ascii  = dec3_zeropad( (max_k>0) ? (max_k-10'd1) : max_k );
wire [23:0] nb_k_ascii    = dec3_zeropad( max_k );
wire [23:0] nb_kp1_ascii  = dec3_zeropad( (max_k<(NFFT-1)) ? (max_k+10'd1) : max_k );

wire [39:0] nb_m1_ascii   = dec5_trim(m1);
wire [39:0] nb_m2_ascii   = dec5_trim(m2);
wire [39:0] nb_m3_ascii   = dec5_trim(m3);

// ==================== 修复：峰值附近数据捕获 ====================
reg [9:0] peak_bin_captured;
reg [15:0] peak_mag_captured;
reg [15:0] peak_neighborhood [0:9];

// 删除原来的多个always块，只保留这一个：
always @(posedge ad_clk or negedge rst_n) begin
    if(!rst_n) begin
        peak_bin_captured <= 10'd0;
        peak_mag_captured <= 16'd0;
        peak_neighborhood[0] <= 16'd0;
        peak_neighborhood[1] <= 16'd0;
        peak_neighborhood[2] <= 16'd0;
        peak_neighborhood[3] <= 16'd0;
        peak_neighborhood[4] <= 16'd0;
        peak_neighborhood[5] <= 16'd0;
        peak_neighborhood[6] <= 16'd0;
        peak_neighborhood[7] <= 16'd0;
        peak_neighborhood[8] <= 16'd0;
        peak_neighborhood[9] <= 16'd0;
    end else begin
        // 峰值捕获逻辑
        if(fft_out_valid && (bin_idx > 10'd0 && bin_idx < HALF)) begin
            if(mag_safe > max_mag) begin
                peak_bin_captured <= bin_idx;
                peak_mag_captured <= mag_safe;
            end
        end
        
        // 峰值附近数据捕获逻辑
        if(fft_frame_done) begin
            // 捕获峰值前3个和后6个bin的数据
            if(peak_bin_captured >= 3 && peak_bin_captured < (HALF-6)) begin
                peak_neighborhood[0] <= mag_ram[peak_bin_captured - 3];
                peak_neighborhood[1] <= mag_ram[peak_bin_captured - 2];
                peak_neighborhood[2] <= mag_ram[peak_bin_captured - 1];
                peak_neighborhood[3] <= mag_ram[peak_bin_captured];      // 峰值
                peak_neighborhood[4] <= mag_ram[peak_bin_captured + 1];
                peak_neighborhood[5] <= mag_ram[peak_bin_captured + 2];
                peak_neighborhood[6] <= mag_ram[peak_bin_captured + 3];
                peak_neighborhood[7] <= mag_ram[peak_bin_captured + 4];
                peak_neighborhood[8] <= mag_ram[peak_bin_captured + 5];
                peak_neighborhood[9] <= mag_ram[peak_bin_captured + 6];
            end
        end
    end
end

// 峰值附近bin的ASCII值
wire [39:0] nb_m3_ascii_ext = dec5_trim(peak_neighborhood[0]);  // bin-3
wire [39:0] nb_m2_ascii_ext = dec5_trim(peak_neighborhood[1]);  // bin-2  
wire [39:0] nb_m1_ascii_ext = dec5_trim(peak_neighborhood[2]);  // bin-1
wire [39:0] nb_p0_ascii_ext = dec5_trim(peak_neighborhood[3]);  // bin (峰值)
wire [39:0] nb_p1_ascii_ext = dec5_trim(peak_neighborhood[4]);  // bin+1
wire [39:0] nb_p2_ascii_ext = dec5_trim(peak_neighborhood[5]);  // bin+2
wire [39:0] nb_p3_ascii_ext = dec5_trim(peak_neighborhood[6]);  // bin+3
wire [39:0] nb_p4_ascii_ext = dec5_trim(peak_neighborhood[7]);  // bin+4
wire [39:0] nb_p5_ascii_ext = dec5_trim(peak_neighborhood[8]);  // bin+5
wire [39:0] nb_p6_ascii_ext = dec5_trim(peak_neighborhood[9]);  // bin+6

// 峰值附近bin的编号ASCII
wire [23:0] nb_bin_m3 = dec3_zeropad(peak_bin_captured - 3);
wire [23:0] nb_bin_m2 = dec3_zeropad(peak_bin_captured - 2);
wire [23:0] nb_bin_m1 = dec3_zeropad(peak_bin_captured - 1);
wire [23:0] nb_bin_p0 = dec3_zeropad(peak_bin_captured);
wire [23:0] nb_bin_p1 = dec3_zeropad(peak_bin_captured + 1);
wire [23:0] nb_bin_p2 = dec3_zeropad(peak_bin_captured + 2);
wire [23:0] nb_bin_p3 = dec3_zeropad(peak_bin_captured + 3);
wire [23:0] nb_bin_p4 = dec3_zeropad(peak_bin_captured + 4);
wire [23:0] nb_bin_p5 = dec3_zeropad(peak_bin_captured + 5);
wire [23:0] nb_bin_p6 = dec3_zeropad(peak_bin_captured + 6);

// 打印状态机
reg  [8:0] ps;           // 打印步进（0..END）
reg        start_print;  // 触发打印
reg        printing;     // 打印中

localparam [8:0] PS_END = 9'd250;  // 扩展结束索引

always @(posedge ad_clk or negedge rst_n) begin
    if(!rst_n) begin
        start_print <= 1'b0;
        printing    <= 1'b0;
        ps          <= 9'd0;
    end else begin
        if(fft_frame_done && !printing) begin
            start_print <= 1'b1;
        end
        if(start_print && !printing) begin
            printing    <= 1'b1;
            start_print <= 1'b0;
            ps          <= 9'd0;
        end
        if(printing && uart_tx_pluse) begin
            if(ps == PS_END) begin
                printing <= 1'b0;  // 本帧打印完成
            end else begin
                ps <= ps + 9'd1;
            end
        end
    end
end

// 每拍输出哪个字符（PEAK/HARM/NBHD + 峰值附近数据）
always @(*) begin
    uart_tx_data = 8'h20; // 默认空格
    case(ps)
        // Line 1: "PEAK k=028 d=+0.00 f~812.109kHz MAG=xxxxx\r\n"
        9'd0:  uart_tx_data = "P";
        9'd1:  uart_tx_data = "E";
        9'd2:  uart_tx_data = "A";
        9'd3:  uart_tx_data = "K";
        9'd4:  uart_tx_data = " ";
        9'd5:  uart_tx_data = "k";
        9'd6:  uart_tx_data = "=";
        9'd7:  uart_tx_data = k3_ascii[23:16];
        9'd8:  uart_tx_data = k3_ascii[15:8];
        9'd9:  uart_tx_data = k3_ascii[7:0];
        9'd10: uart_tx_data = " ";
        9'd11: uart_tx_data = "d";     // 暂用 d 代表 δ
        9'd12: uart_tx_data = "=";
        9'd13: uart_tx_data = "+";     // δ=0 → +0.00
        9'd14: uart_tx_data = "0";
        9'd15: uart_tx_data = ".";
        9'd16: uart_tx_data = "0";
        9'd17: uart_tx_data = "0";
        9'd18: uart_tx_data = " ";
        9'd19: uart_tx_data = "f";
        9'd20: uart_tx_data = "~";     // 代替 ≈
        9'd21: uart_tx_data = f_kHz_int_ascii[39:32];
        9'd22: uart_tx_data = f_kHz_int_ascii[31:24];
        9'd23: uart_tx_data = f_kHz_int_ascii[23:16];
        9'd24: uart_tx_data = f_kHz_int_ascii[15:8];
        9'd25: uart_tx_data = f_kHz_int_ascii[7:0];
        9'd26: uart_tx_data = ".";
        9'd27: uart_tx_data = f_frac_ascii[23:16];
        9'd28: uart_tx_data = f_frac_ascii[15:8];
        9'd29: uart_tx_data = f_frac_ascii[7:0];
        9'd30: uart_tx_data = "k";
        9'd31: uart_tx_data = "H";
        9'd32: uart_tx_data = "z";
        9'd33: uart_tx_data = " ";
        9'd34: uart_tx_data = "M";
        9'd35: uart_tx_data = "A";
        9'd36: uart_tx_data = "G";
        9'd37: uart_tx_data = "=";
        9'd38: uart_tx_data = mag_ascii[39:32];
        9'd39: uart_tx_data = mag_ascii[31:24];
        9'd40: uart_tx_data = mag_ascii[23:16];
        9'd41: uart_tx_data = mag_ascii[15:8];
        9'd42: uart_tx_data = mag_ascii[7:0];
        9'd43: uart_tx_data = 8'h0D;
        9'd44: uart_tx_data = 8'h0A;

        // Line 2: "HARM m=2 k~056 f~1.624kHz MAG=xxxxx\r\n"
        9'd45: uart_tx_data = "H";
        9'd46: uart_tx_data = "A";
        9'd47: uart_tx_data = "R";
        9'd48: uart_tx_data = "M";
        9'd49: uart_tx_data = " ";
        9'd50: uart_tx_data = "m";
        9'd51: uart_tx_data = "=";
        9'd52: uart_tx_data = "2";
        9'd53: uart_tx_data = " ";
        9'd54: uart_tx_data = "k";
        9'd55: uart_tx_data = "~";
        9'd56: uart_tx_data = k2_ascii[23:16];
        9'd57: uart_tx_data = k2_ascii[15:8];
        9'd58: uart_tx_data = k2_ascii[7:0];
        9'd59: uart_tx_data = " ";
        9'd60: uart_tx_data = "f";
        9'd61: uart_tx_data = "~";
        9'd62: uart_tx_data = f2_kHz_int_ascii[39:32];
        9'd63: uart_tx_data = f2_kHz_int_ascii[31:24];
        9'd64: uart_tx_data = f2_kHz_int_ascii[23:16];
        9'd65: uart_tx_data = f2_kHz_int_ascii[15:8];
        9'd66: uart_tx_data = f2_kHz_int_ascii[7:0];
        9'd67: uart_tx_data = ".";
        9'd68: uart_tx_data = f2_frac_ascii[23:16];
        9'd69: uart_tx_data = f2_frac_ascii[15:8];
        9'd70: uart_tx_data = f2_frac_ascii[7:0];
        9'd71: uart_tx_data = "k";
        9'd72: uart_tx_data = "H";
        9'd73: uart_tx_data = "z";
        9'd74: uart_tx_data = " ";
        9'd75: uart_tx_data = "M";
        9'd76: uart_tx_data = "A";
        9'd77: uart_tx_data = "G";
        9'd78: uart_tx_data = "=";
        9'd79: uart_tx_data = h2mag_ascii[39:32];
        9'd80: uart_tx_data = h2mag_ascii[31:24];
        9'd81: uart_tx_data = h2mag_ascii[23:16];
        9'd82: uart_tx_data = h2mag_ascii[15:8];
        9'd83: uart_tx_data = h2mag_ascii[7:0];
        9'd84: uart_tx_data = 8'h0D;
        9'd85: uart_tx_data = 8'h0A;

        // Line 3: "NBHD k=027..029 : M[27]=..., M[28]=..., M[29]=...\r\n"
        9'd86:  uart_tx_data = "N";
        9'd87:  uart_tx_data = "B";
        9'd88:  uart_tx_data = "H";
        9'd89:  uart_tx_data = "D";
        9'd90:  uart_tx_data = " ";
        9'd91:  uart_tx_data = "k";
        9'd92:  uart_tx_data = "=";
        9'd93:  uart_tx_data = nb_km1_ascii[23:16];
        9'd94:  uart_tx_data = nb_km1_ascii[15:8];
        9'd95:  uart_tx_data = nb_km1_ascii[7:0];
        9'd96:  uart_tx_data = ".";
        9'd97:  uart_tx_data = ".";
        9'd98:  uart_tx_data = nb_kp1_ascii[23:16];
        9'd99:  uart_tx_data = nb_kp1_ascii[15:8];
        9'd100: uart_tx_data = nb_kp1_ascii[7:0];
        9'd101: uart_tx_data = " ";
        9'd102: uart_tx_data = ":";
        9'd103: uart_tx_data = " ";
        // M[k-1]
        9'd104: uart_tx_data = "M";
        9'd105: uart_tx_data = "[";
        9'd106: uart_tx_data = nb_km1_ascii[23:16];
        9'd107: uart_tx_data = nb_km1_ascii[15:8];
        9'd108: uart_tx_data = nb_km1_ascii[7:0];
        9'd109: uart_tx_data = "]";
        9'd110: uart_tx_data = "=";
        9'd111: uart_tx_data = nb_m1_ascii[39:32];
        9'd112: uart_tx_data = nb_m1_ascii[31:24];
        9'd113: uart_tx_data = nb_m1_ascii[23:16];
        9'd114: uart_tx_data = nb_m1_ascii[15:8];
        9'd115: uart_tx_data = nb_m1_ascii[7:0];
        9'd116: uart_tx_data = ",";
        9'd117: uart_tx_data = " ";
        // M[k]
        9'd118: uart_tx_data = "M";
        9'd119: uart_tx_data = "[";
        9'd120: uart_tx_data = nb_k_ascii[23:16];
        9'd121: uart_tx_data = nb_k_ascii[15:8];
        9'd122: uart_tx_data = nb_k_ascii[7:0];
        9'd123: uart_tx_data = "]";
        9'd124: uart_tx_data = "=";
        9'd125: uart_tx_data = nb_m2_ascii[39:32];
        9'd126: uart_tx_data = nb_m2_ascii[31:24];
        9'd127: uart_tx_data = nb_m2_ascii[23:16];
        9'd128: uart_tx_data = nb_m2_ascii[15:8];
        9'd129: uart_tx_data = nb_m2_ascii[7:0];
        9'd130: uart_tx_data = ",";
        9'd131: uart_tx_data = " ";
        // M[k+1]
        9'd132: uart_tx_data = "M";
        9'd133: uart_tx_data = "[";
        9'd134: uart_tx_data = nb_kp1_ascii[23:16];
        9'd135: uart_tx_data = nb_kp1_ascii[15:8];
        9'd136: uart_tx_data = nb_kp1_ascii[7:0];
        9'd137: uart_tx_data = "]";
        9'd138: uart_tx_data = "=";
        9'd139: uart_tx_data = nb_m3_ascii[39:32];
        9'd140: uart_tx_data = nb_m3_ascii[31:24];
        9'd141: uart_tx_data = nb_m3_ascii[23:16];
        9'd142: uart_tx_data = nb_m3_ascii[15:8];
        9'd143: uart_tx_data = nb_m3_ascii[7:0];
        9'd144: uart_tx_data = 8'h0D;
        9'd145: uart_tx_data = 8'h0A;

        // Line 4: 峰值附近数据 "PEAK_NBHD: M[001]=xxxxx, M[002]=xxxxx, ...\r\n"
        9'd146: uart_tx_data = "P";
        9'd147: uart_tx_data = "E";
        9'd148: uart_tx_data = "A";
        9'd149: uart_tx_data = "K";
        9'd150: uart_tx_data = "_";
        9'd151: uart_tx_data = "N";
        9'd152: uart_tx_data = "B";
        9'd153: uart_tx_data = "H";
        9'd154: uart_tx_data = "D";
        9'd155: uart_tx_data = ":";
        9'd156: uart_tx_data = 8'h0D;
        9'd157: uart_tx_data = 8'h0A;

        // Bin-3 到 Bin-1 (第一行)
        9'd158: uart_tx_data = "M";
        9'd159: uart_tx_data = "[";
        9'd160: uart_tx_data = nb_bin_m3[23:16];
        9'd161: uart_tx_data = nb_bin_m3[15:8];
        9'd162: uart_tx_data = nb_bin_m3[7:0];
        9'd163: uart_tx_data = "]";
        9'd164: uart_tx_data = "=";
        9'd165: uart_tx_data = nb_m3_ascii_ext[39:32];
        9'd166: uart_tx_data = nb_m3_ascii_ext[31:24];
        9'd167: uart_tx_data = nb_m3_ascii_ext[23:16];
        9'd168: uart_tx_data = nb_m3_ascii_ext[15:8];
        9'd169: uart_tx_data = nb_m3_ascii_ext[7:0];
        9'd170: uart_tx_data = ",";
        9'd171: uart_tx_data = " ";

        9'd172: uart_tx_data = "M";
        9'd173: uart_tx_data = "[";
        9'd174: uart_tx_data = nb_bin_m2[23:16];
        9'd175: uart_tx_data = nb_bin_m2[15:8];
        9'd176: uart_tx_data = nb_bin_m2[7:0];
        9'd177: uart_tx_data = "]";
        9'd178: uart_tx_data = "=";
        9'd179: uart_tx_data = nb_m2_ascii_ext[39:32];
        9'd180: uart_tx_data = nb_m2_ascii_ext[31:24];
        9'd181: uart_tx_data = nb_m2_ascii_ext[23:16];
        9'd182: uart_tx_data = nb_m2_ascii_ext[15:8];
        9'd183: uart_tx_data = nb_m2_ascii_ext[7:0];
        9'd184: uart_tx_data = ",";
        9'd185: uart_tx_data = " ";

        9'd186: uart_tx_data = "M";
        9'd187: uart_tx_data = "[";
        9'd188: uart_tx_data = nb_bin_m1[23:16];
        9'd189: uart_tx_data = nb_bin_m1[15:8];
        9'd190: uart_tx_data = nb_bin_m1[7:0];
        9'd191: uart_tx_data = "]";
        9'd192: uart_tx_data = "=";
        9'd193: uart_tx_data = nb_m1_ascii_ext[39:32];
        9'd194: uart_tx_data = nb_m1_ascii_ext[31:24];
        9'd195: uart_tx_data = nb_m1_ascii_ext[23:16];
        9'd196: uart_tx_data = nb_m1_ascii_ext[15:8];
        9'd197: uart_tx_data = nb_m1_ascii_ext[7:0];
        9'd198: uart_tx_data = 8'h0D;
        9'd199: uart_tx_data = 8'h0A;

        // Bin (峰值) 到 Bin+2 (第二行)
        9'd200: uart_tx_data = "M";
        9'd201: uart_tx_data = "[";
        9'd202: uart_tx_data = nb_bin_p0[23:16];
        9'd203: uart_tx_data = nb_bin_p0[15:8];
        9'd204: uart_tx_data = nb_bin_p0[7:0];
        9'd205: uart_tx_data = "]";
        9'd206: uart_tx_data = "=";
        9'd207: uart_tx_data = nb_p0_ascii_ext[39:32];
        9'd208: uart_tx_data = nb_p0_ascii_ext[31:24];
        9'd209: uart_tx_data = nb_p0_ascii_ext[23:16];
        9'd210: uart_tx_data = nb_p0_ascii_ext[15:8];
        9'd211: uart_tx_data = nb_p0_ascii_ext[7:0];
        9'd212: uart_tx_data = ",";
        9'd213: uart_tx_data = " ";

        9'd214: uart_tx_data = "M";
        9'd215: uart_tx_data = "[";
        9'd216: uart_tx_data = nb_bin_p1[23:16];
        9'd217: uart_tx_data = nb_bin_p1[15:8];
        9'd218: uart_tx_data = nb_bin_p1[7:0];
        9'd219: uart_tx_data = "]";
        9'd220: uart_tx_data = "=";
        9'd221: uart_tx_data = nb_p1_ascii_ext[39:32];
        9'd222: uart_tx_data = nb_p1_ascii_ext[31:24];
        9'd223: uart_tx_data = nb_p1_ascii_ext[23:16];
        9'd224: uart_tx_data = nb_p1_ascii_ext[15:8];
        9'd225: uart_tx_data = nb_p1_ascii_ext[7:0];
        9'd226: uart_tx_data = ",";
        9'd227: uart_tx_data = " ";

        9'd228: uart_tx_data = "M";
        9'd229: uart_tx_data = "[";
        9'd230: uart_tx_data = nb_bin_p2[23:16];
        9'd231: uart_tx_data = nb_bin_p2[15:8];
        9'd232: uart_tx_data = nb_bin_p2[7:0];
        9'd233: uart_tx_data = "]";
        9'd234: uart_tx_data = "=";
        9'd235: uart_tx_data = nb_p2_ascii_ext[39:32];
        9'd236: uart_tx_data = nb_p2_ascii_ext[31:24];
        9'd237: uart_tx_data = nb_p2_ascii_ext[23:16];
        9'd238: uart_tx_data = nb_p2_ascii_ext[15:8];
        9'd239: uart_tx_data = nb_p2_ascii_ext[7:0];
        9'd240: uart_tx_data = 8'h0D;
        9'd241: uart_tx_data = 8'h0A;

        // Bin+3 到 Bin+6 (第三行)
        9'd242: uart_tx_data = "M";
        9'd243: uart_tx_data = "[";
        9'd244: uart_tx_data = nb_bin_p3[23:16];
        9'd245: uart_tx_data = nb_bin_p3[15:8];
        9'd246: uart_tx_data = nb_bin_p3[7:0];
        9'd247: uart_tx_data = "]";
        9'd248: uart_tx_data = "=";
        9'd249: uart_tx_data = nb_p3_ascii_ext[39:32];
        9'd250: uart_tx_data = nb_p3_ascii_ext[31:24];
        9'd251: uart_tx_data = nb_p3_ascii_ext[23:16];
        9'd252: uart_tx_data = nb_p3_ascii_ext[15:8];
        9'd253: uart_tx_data = nb_p3_ascii_ext[7:0];
        9'd254: uart_tx_data = ",";
        9'd255: uart_tx_data = " ";

        9'd256: uart_tx_data = "M";
        9'd257: uart_tx_data = "[";
        9'd258: uart_tx_data = nb_bin_p4[23:16];
        9'd259: uart_tx_data = nb_bin_p4[15:8];
        9'd260: uart_tx_data = nb_bin_p4[7:0];
        9'd261: uart_tx_data = "]";
        9'd262: uart_tx_data = "=";
        9'd263: uart_tx_data = nb_p4_ascii_ext[39:32];
        9'd264: uart_tx_data = nb_p4_ascii_ext[31:24];
        9'd265: uart_tx_data = nb_p4_ascii_ext[23:16];
        9'd266: uart_tx_data = nb_p4_ascii_ext[15:8];
        9'd267: uart_tx_data = nb_p4_ascii_ext[7:0];
        9'd268: uart_tx_data = ",";
        9'd269: uart_tx_data = " ";

        9'd270: uart_tx_data = "M";
        9'd271: uart_tx_data = "[";
        9'd272: uart_tx_data = nb_bin_p5[23:16];
        9'd273: uart_tx_data = nb_bin_p5[15:8];
        9'd274: uart_tx_data = nb_bin_p5[7:0];
        9'd275: uart_tx_data = "]";
        9'd276: uart_tx_data = "=";
        9'd277: uart_tx_data = nb_p5_ascii_ext[39:32];
        9'd278: uart_tx_data = nb_p5_ascii_ext[31:24];
        9'd279: uart_tx_data = nb_p5_ascii_ext[23:16];
        9'd280: uart_tx_data = nb_p5_ascii_ext[15:8];
        9'd281: uart_tx_data = nb_p5_ascii_ext[7:0];
        9'd282: uart_tx_data = ",";
        9'd283: uart_tx_data = " ";

        9'd284: uart_tx_data = "M";
        9'd285: uart_tx_data = "[";
        9'd286: uart_tx_data = nb_bin_p6[23:16];
        9'd287: uart_tx_data = nb_bin_p6[15:8];
        9'd288: uart_tx_data = nb_bin_p6[7:0];
        9'd289: uart_tx_data = "]";
        9'd290: uart_tx_data = "=";
        9'd291: uart_tx_data = nb_p6_ascii_ext[39:32];
        9'd292: uart_tx_data = nb_p6_ascii_ext[31:24];
        9'd293: uart_tx_data = nb_p6_ascii_ext[23:16];
        9'd294: uart_tx_data = nb_p6_ascii_ext[15:8];
        9'd295: uart_tx_data = nb_p6_ascii_ext[7:0];
        9'd296: uart_tx_data = 8'h0D;
        9'd297: uart_tx_data = 8'h0A;

        default: uart_tx_data = 8'h20;
    endcase
end

  // -----------------------------------------------
  // 10) 打印完成 → 触发重采样
  // -----------------------------------------------
  always @(posedge ad_clk or negedge rst_n) begin
    if(!rst_n) begin
      resample_req <= 1'b0;
    end else begin
      // 当打印结束且 FFT 输入不在发送时，触发下一帧采样
      if(!resample_req && !sending && !printing && frame_ready) begin
        resample_req <= 1'b1;
      end else if(resample_req) begin
        resample_req <= 1'b0; // 拉一拍脉冲即可
      end
    end
  end

endmodule
