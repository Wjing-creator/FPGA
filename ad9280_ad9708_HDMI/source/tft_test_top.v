`timescale 1ns / 1ps

module tft_test_top(
    input   wire    clk,            // 系统时钟 (27MHz) - 对应FDC中的clk
    input   wire    rstn,           // 系统复位 (低电平有效) - 对应FDC中的rstn
    
    // ST7789 TFT屏幕接口 - 根据FDC修改端口名称
    output  wire    lcd_scl,        // SPI时钟 (对应FDC中的lcd_scl)
    output  wire    lcd_sda,        // SPI数据输出 (对应FDC中的lcd_sda)
    output  wire    lcd_cs,         // SPI片选 (对应FDC中的lcd_cs)
    output  wire    lcd_dc,         // 数据/命令选择 (对应FDC中的lcd_dc)
    output  wire    lcd_rst,        // 屏幕复位 (对应FDC中的lcd_rst)
    output  wire    lcd_blk         // 屏幕背光 (对应FDC中的lcd_blk)
);

// ==================== 参数定义 ====================
parameter CLK_FREQ  = 27_000_000;   // 系统时钟频率 27MHz
parameter SPI_FREQ  = 4_000_000;    // SPI时钟频率 4MHz

// ==================== 内部信号定义 ====================
wire        tft_start;
wire        tft_ready;
wire [7:0]  tft_tx_data;
wire        tft_tx_req;
wire        tft_tx_done;
wire        tft_dc;

// ==================== TFT控制器实例化 ====================
st7789_driver #(
    .CLK_FREQ(CLK_FREQ),
    .SPI_FREQ(SPI_FREQ)
) u_st7789_driver (
    .clk            (clk),          // 使用clk而不是sys_clk
    .rst_n          (rstn),         // 使用rstn而不是sys_rst_n
    
    // 用户接口
    .start_i        (tft_start),
    .ready_o        (tft_ready),
    .tx_data_i      (tft_tx_data),
    .tx_req_o       (tft_tx_req),
    .tx_done_i      (tft_tx_done),
    .dc_o           (tft_dc),
    
    // 屏幕硬件接口 - 使用FDC中的端口名称
    .lcd_scl        (lcd_scl),      // 对应FDC中的lcd_scl (AB25)
    .lcd_sda        (lcd_sda),      // 对应FDC中的lcd_sda (AA24)
    .lcd_cs         (lcd_cs),       // 对应FDC中的lcd_cs (W19)
    .lcd_dc         (lcd_dc),       // 对应FDC中的lcd_dc (U25)
    .lcd_rst        (lcd_rst),      // 对应FDC中的lcd_rst (U26)
    .lcd_blk        (lcd_blk)       // 对应FDC中的lcd_blk (V19)
);

// ==================== SPI发送器实例化 ====================
spi_master #(
    .CLK_DIV(CLK_FREQ/(2*SPI_FREQ))
) u_spi_master (
    .clk            (clk),
    .rst_n          (rstn),
    
    // 用户接口
    .tx_data_i      (tft_tx_data),
    .tx_start_i     (tft_tx_req),
    .tx_done_o      (tft_tx_done),
    
    // SPI接口 - 使用FDC中的端口名称
    .spi_sclk       (lcd_scl),
    .spi_mosi       (lcd_sda),
    .spi_cs         (lcd_cs)
);

// ==================== 测试图案生成器 ====================
test_pattern_gen u_test_pattern_gen (
    .clk            (clk),
    .rst_n          (rstn),
    
    // TFT控制接口
    .tft_start_o    (tft_start),
    .tft_ready_i    (tft_ready),
    .tft_tx_data_o  (tft_tx_data),
    .tft_dc_i       (tft_dc)
);

endmodule