`timescale 1ns / 1ps

module tft_test_top(
    input   wire    clk,        // 系统时钟 (27MHz)
    input   wire    rstn,       // 系统复位 (低电平有效)
    
    // ST7789 TFT屏幕接口
    output  wire    lcd_scl,    // SPI时钟
    output  wire    lcd_sda,    // SPI数据输出
    output  wire    lcd_cs,     // SPI片选
    output  wire    lcd_dc,     // 数据/命令选择
    output  wire    lcd_rst,    // 屏幕复位
    output  wire    lcd_blk,    // 屏幕背光
    
    // 调试输出到LED
    output  wire [4:0] debug_state,  // 状态指示
    
    // ========== 新增：FFT数据接口 ==========
    input   wire [959:0] fft_key_data,    // FFT频谱数据 (160位)
    input   wire         fft_data_valid,   // FFT数据有效信号
// ========== 新增：真实FFT峰值信息 ==========
    input   wire [15:0] real_peak_magnitude,  // 真实主峰幅值
    input   wire [5:0]  real_peak_bin         // 真实主峰bin
);

// ==================== 内部信号声明 ====================
parameter CLK_FREQ  = 27_000_000;   // 系统时钟频率 27MHz

wire [7:0]  tft_tx_data;
wire        tft_tx_req;
wire        tft_tx_done;
wire        tft_dc;
wire [4:0]  tft_debug_state;

// ========== FFT数据相关信号 ==========
reg [959:0] latched_fft_data;  // 锁存的FFT数据 (160位)
reg fft_data_ready;
reg frame_displayed;  // 标记是否已经显示了一帧

// ==================== ST7789驱动实例化 ====================
st7789_fixed_driver #(
    .CLK_FREQ(CLK_FREQ)
) u_st7789_driver (
    .clk            (clk),
    .rst_n          (rstn),
    
    // 发送接口
    .tx_data_o      (tft_tx_data),
    .tx_req_o       (tft_tx_req),
    .tx_done_i      (tft_tx_done),
    .dc_o           (tft_dc),
    
    // 屏幕硬件接口
    .lcd_rst        (lcd_rst),
    .lcd_blk        (lcd_blk),
    
    // ========== FFT数据接口 ==========
    .fft_key_data   (fft_key_data),
    .fft_data_valid (fft_data_valid),

   // ========== 新增：真实FFT峰值信息 ==========
    .real_peak_magnitude (real_peak_magnitude),
    .real_peak_bin      (real_peak_bin),
    
    // 调试输出
    .debug_state_o  (tft_debug_state)
);

// ==================== SPI发送器实例化 ====================
fixed_spi_master #(
    .CLK_DIV(27)  // 27MHz / 27 = 1MHz SPI时钟
) u_spi_master (
    .clk            (clk),
    .rst_n          (rstn),
    
    // 用户接口
    .tx_data_i      (tft_tx_data),
    .tx_start_i     (tft_tx_req),
    .tx_done_o      (tft_tx_done),
    
    // SPI接口
    .spi_sclk       (lcd_scl),
    .spi_mosi       (lcd_sda),
    .spi_cs         (lcd_cs)
);

// 直接连接信号
assign lcd_dc = tft_dc;
assign debug_state = tft_debug_state;

endmodule