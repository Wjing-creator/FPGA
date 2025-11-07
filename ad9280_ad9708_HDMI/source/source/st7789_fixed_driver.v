`timescale 1ns / 1ps

module st7789_fixed_driver #(
    parameter CLK_FREQ = 27_000_000
)(
    input   wire        clk,            // 系统时钟
    input   wire        rst_n,          // 系统复位
    
    // 发送接口
    output  reg [7:0]   tx_data_o,      // 发送数据
    output  reg         tx_req_o,       // 发送请求
    input   wire        tx_done_i,      // 发送完成
    output  reg         dc_o,           // 数据/命令选择
    
    // 屏幕硬件接口
    output  reg         lcd_rst,        // 屏幕复位
    output  reg         lcd_blk,        // 屏幕背光
    
    // ========== 新增FFT数据接口 ==========
    input   wire [959:0] fft_key_data,    // 56个关键频点的打包数据
    input   wire         fft_data_valid,  // FFT数据有效

 // ========== 新增：真实FFT峰值信息 ==========
    input   wire [15:0] real_peak_magnitude,  // 真实主峰幅值
    input   wire [5:0]  real_peak_bin,         // 真实主峰bin

    // 调试输出
    output  reg [4:0]   debug_state_o   // 状态指示
);

// ==================== 状态定义 ====================
localparam [4:0] 
    S_RESET_L   = 5'd0,
    S_RESET_H   = 5'd1,
    S_SWRESET   = 5'd2,
    S_SLPOUT    = 5'd3,
    S_COLMOD    = 5'd4,
    S_DISPON    = 5'd5,
    S_RAMWR     = 5'd6,
    S_DRAW      = 5'd7,
    S_DONE      = 5'd8;

// ==================== 波形识别相关信号 ====================
reg [1:0] wave_type; // 波形类型: 00-正弦波, 01-方波, 10-三角波, 11-未知
reg wave_detected;   // 波形识别完成标志

// 波形识别参数
localparam WAVE_SINE     = 2'b00;
localparam WAVE_SQUARE   = 2'b01;
localparam WAVE_TRIANGLE = 2'b10;
localparam WAVE_UNKNOWN  = 2'b11;

// 波形识别用的临时信号（使用reg类型）
reg [15:0] mag_bin0, mag_bin1, mag_bin2,mag_bin3;
reg [15:0] harmonic_ratio_1, harmonic_ratio_2, harmonic_ratio_3;
reg [15:0] total_energy;
reg [15:0] hr1,hr2,hr3;
reg [15:0] debug_mag_bin0, debug_mag_bin1, debug_mag_bin2;

// 小数点 (DOT) 字符位图 (16x16)
localparam [15:0] DOT_0  = 16'b0000000000000000;
localparam [15:0] DOT_1  = 16'b0000000000000000;
localparam [15:0] DOT_2  = 16'b0000000000000000;
localparam [15:0] DOT_3  = 16'b0000000000000000;
localparam [15:0] DOT_4  = 16'b0000000000000000;
localparam [15:0] DOT_5  = 16'b0000000000000000;
localparam [15:0] DOT_6  = 16'b0000000000000000;
localparam [15:0] DOT_7  = 16'b0000000000000000;
localparam [15:0] DOT_8  = 16'b0000000000000000;
localparam [15:0] DOT_9  = 16'b0000000000000000;
localparam [15:0] DOT_10 = 16'b0000000000000000;
localparam [15:0] DOT_11 = 16'b0000000000000000;
localparam [15:0] DOT_12 = 16'b0000000000000000;
localparam [15:0] DOT_13 = 16'b0000000110000000;
localparam [15:0] DOT_14 = 16'b0000001111000000;
localparam [15:0] DOT_15 = 16'b0000000110000000;


// 正弦波 (SINE) 字符位图 (16x16)
localparam [15:0] SINE_0  = 16'b0000000000000000;
localparam [15:0] SINE_1  = 16'b0000000110000000;
localparam [15:0] SINE_2  = 16'b0000001111000000;
localparam [15:0] SINE_3  = 16'b0000011001100000;
localparam [15:0] SINE_4  = 16'b0000110000110000;
localparam [15:0] SINE_5  = 16'b0001100000011000;
localparam [15:0] SINE_6  = 16'b0011000000001100;
localparam [15:0] SINE_7  = 16'b0110000000000110;
localparam [15:0] SINE_8  = 16'b0110000000000110;
localparam [15:0] SINE_9  = 16'b0011000000001100;
localparam [15:0] SINE_10 = 16'b0001100000011000;
localparam [15:0] SINE_11 = 16'b0000110000110000;
localparam [15:0] SINE_12 = 16'b0000011001100000;
localparam [15:0] SINE_13 = 16'b0000001111000000;
localparam [15:0] SINE_14 = 16'b0000000110000000;
localparam [15:0] SINE_15 = 16'b0000000000000000;

// 方波 (SQUARE) 字符位图 (16x16)
localparam [15:0] SQUARE_0  = 16'b0000000000000000;
localparam [15:0] SQUARE_1  = 16'b0111111111111110;
localparam [15:0] SQUARE_2  = 16'b0111111111111110;
localparam [15:0] SQUARE_3  = 16'b0110000000000110;
localparam [15:0] SQUARE_4  = 16'b0110000000000110;
localparam [15:0] SQUARE_5  = 16'b0110000000000110;
localparam [15:0] SQUARE_6  = 16'b0110000000000110;
localparam [15:0] SQUARE_7  = 16'b0110000000000110;
localparam [15:0] SQUARE_8  = 16'b0110000000000110;
localparam [15:0] SQUARE_9  = 16'b0110000000000110;
localparam [15:0] SQUARE_10 = 16'b0110000000000110;
localparam [15:0] SQUARE_11 = 16'b0110000000000110;
localparam [15:0] SQUARE_12 = 16'b0110000000000110;
localparam [15:0] SQUARE_13 = 16'b0111111111111110;
localparam [15:0] SQUARE_14 = 16'b0111111111111110;
localparam [15:0] SQUARE_15 = 16'b0000000000000000;

// 三角波 (TRIANGLE) 字符位图 (16x16)
localparam [15:0] TRIANGLE_0  = 16'b0000000000000000;
localparam [15:0] TRIANGLE_1  = 16'b0000000000000110;
localparam [15:0] TRIANGLE_2  = 16'b0000000000011110;
localparam [15:0] TRIANGLE_3  = 16'b0000000001111110;
localparam [15:0] TRIANGLE_4  = 16'b0000000111000110;
localparam [15:0] TRIANGLE_5  = 16'b0000011100000110;
localparam [15:0] TRIANGLE_6  = 16'b0001110000000110;
localparam [15:0] TRIANGLE_7  = 16'b0111000000000110;
localparam [15:0] TRIANGLE_8  = 16'b0111000000000110;
localparam [15:0] TRIANGLE_9  = 16'b0001110000000110;
localparam [15:0] TRIANGLE_10 = 16'b0000011100000110;
localparam [15:0] TRIANGLE_11 = 16'b0000000111000110;
localparam [15:0] TRIANGLE_12 = 16'b0000000001111110;
localparam [15:0] TRIANGLE_13 = 16'b0000000000011110;
localparam [15:0] TRIANGLE_14 = 16'b0000000000000110;
localparam [15:0] TRIANGLE_15 = 16'b0000000000000000;

// 字符 'V' 的位图 (16x16)
localparam [15:0] CHAR_V_0  = 16'b0000000000000000;
localparam [15:0] CHAR_V_1  = 16'b0110000000000110;
localparam [15:0] CHAR_V_2  = 16'b0110000000000110;
localparam [15:0] CHAR_V_3  = 16'b0110000000000110;
localparam [15:0] CHAR_V_4  = 16'b0011000000001100;
localparam [15:0] CHAR_V_5  = 16'b0011000000001100;
localparam [15:0] CHAR_V_6  = 16'b0001100000011000;
localparam [15:0] CHAR_V_7  = 16'b0001100000011000;
localparam [15:0] CHAR_V_8  = 16'b0000110000110000;
localparam [15:0] CHAR_V_9  = 16'b0000110000110000;
localparam [15:0] CHAR_V_10 = 16'b0000011001100000;
localparam [15:0] CHAR_V_11 = 16'b0000011001100000;
localparam [15:0] CHAR_V_12 = 16'b0000001111000000;
localparam [15:0] CHAR_V_13 = 16'b0000001111000000;
localparam [15:0] CHAR_V_14 = 16'b0000000110000000;
localparam [15:0] CHAR_V_15 = 16'b0000000000000000;

// 字符 'p' 的位图 (16x16) - 第一个 p
localparam [15:0] CHAR_p_0  = 16'b0000000000000000;
localparam [15:0] CHAR_p_1  = 16'b0000000000000000;
localparam [15:0] CHAR_p_2  = 16'b0000000000000000;
localparam [15:0] CHAR_p_3  = 16'b0000000000000000;
localparam [15:0] CHAR_p_4  = 16'b0000011011100000;
localparam [15:0] CHAR_p_5  = 16'b0000011111110000;
localparam [15:0] CHAR_p_6  = 16'b0000011000110000;
localparam [15:0] CHAR_p_7  = 16'b0000011000011000;
localparam [15:0] CHAR_p_8  = 16'b0000011000011000;
localparam [15:0] CHAR_p_9  = 16'b0000011000011000;
localparam [15:0] CHAR_p_10 = 16'b0000011000110000;
localparam [15:0] CHAR_p_11 = 16'b0000011111110000;
localparam [15:0] CHAR_p_12 = 16'b0000011011100000;
localparam [15:0] CHAR_p_13 = 16'b0000011000000000;
localparam [15:0] CHAR_p_14 = 16'b0000011000000000;
localparam [15:0] CHAR_p_15 = 16'b0000000000000000;

// 字符 'k' 的位图 (16x16) - x 方向镜像版本
localparam [15:0] CHAR_k_0  = 16'b0000000000000000;
localparam [15:0] CHAR_k_1  = 16'b0000011000000000;  // 镜像：从左边开始
localparam [15:0] CHAR_k_2  = 16'b0000011000000000;
localparam [15:0] CHAR_k_3  = 16'b0000011000000110;
localparam [15:0] CHAR_k_4  = 16'b0000011000001100;
localparam [15:0] CHAR_k_5  = 16'b0000011000011000;
localparam [15:0] CHAR_k_6  = 16'b0000011000110000;
localparam [15:0] CHAR_k_7  = 16'b0000011001100000;
localparam [15:0] CHAR_k_8  = 16'b0000011011000000;
localparam [15:0] CHAR_k_9  = 16'b0000011001100000;
localparam [15:0] CHAR_k_10 = 16'b0000011000110000;
localparam [15:0] CHAR_k_11 = 16'b0000011000011000;
localparam [15:0] CHAR_k_12 = 16'b0000011000001100;
localparam [15:0] CHAR_k_13 = 16'b0000000000000000;
localparam [15:0] CHAR_k_14 = 16'b0000000000000000;
localparam [15:0] CHAR_k_15 = 16'b0000000000000000;

// 字符 'H' 的位图 (16x16) - 确保是H而不是k
localparam [15:0] CHAR_H_0  = 16'b0000000000000000;
localparam [15:0] CHAR_H_1  = 16'b0110000001100000;
localparam [15:0] CHAR_H_2  = 16'b0110000001100000;
localparam [15:0] CHAR_H_3  = 16'b0110000001100000;
localparam [15:0] CHAR_H_4  = 16'b0110000001100000;
localparam [15:0] CHAR_H_5  = 16'b0110000001100000;
localparam [15:0] CHAR_H_6  = 16'b0111111111100000;
localparam [15:0] CHAR_H_7  = 16'b0111111111100000;
localparam [15:0] CHAR_H_8  = 16'b0110000001100000;
localparam [15:0] CHAR_H_9  = 16'b0110000001100000;
localparam [15:0] CHAR_H_10 = 16'b0110000001100000;
localparam [15:0] CHAR_H_11 = 16'b0110000001100000;
localparam [15:0] CHAR_H_12 = 16'b0110000001100000;
localparam [15:0] CHAR_H_13 = 16'b0000000000000000;
localparam [15:0] CHAR_H_14 = 16'b0000000000000000;
localparam [15:0] CHAR_H_15 = 16'b0000000000000000;

// 字符 'z' 的位图 (16x16) - 确保是z而不是k
localparam [15:0] CHAR_z_0  = 16'b0000000000000000;
localparam [15:0] CHAR_z_1  = 16'b0000000000000000;
localparam [15:0] CHAR_z_2  = 16'b0000000000000000;
localparam [15:0] CHAR_z_3  = 16'b0000000000000000;
localparam [15:0] CHAR_z_4  = 16'b0111111111100000;
localparam [15:0] CHAR_z_5  = 16'b0111111111100000;
localparam [15:0] CHAR_z_6  = 16'b0000000110000000;
localparam [15:0] CHAR_z_7  = 16'b0000001100000000;
localparam [15:0] CHAR_z_8  = 16'b0000011000000000;
localparam [15:0] CHAR_z_9  = 16'b0000110000000000;
localparam [15:0] CHAR_z_10 = 16'b0001100000000000;
localparam [15:0] CHAR_z_11 = 16'b0011000000000000;
localparam [15:0] CHAR_z_12 = 16'b0110000000000000;
localparam [15:0] CHAR_z_13 = 16'b0111111111100000;
localparam [15:0] CHAR_z_14 = 16'b0111111111100000;
localparam [15:0] CHAR_z_15 = 16'b0000000000000000;

// 字符 '0' 的位图 (16x16)
localparam [15:0] CHAR_0_0  = 16'b0000000000000000;
localparam [15:0] CHAR_0_1  = 16'b0000111111000000;
localparam [15:0] CHAR_0_2  = 16'b0001111111100000;
localparam [15:0] CHAR_0_3  = 16'b0011100001110000;
localparam [15:0] CHAR_0_4  = 16'b0011000000110000;
localparam [15:0] CHAR_0_5  = 16'b0110000000011000;
localparam [15:0] CHAR_0_6  = 16'b0110000000011000;
localparam [15:0] CHAR_0_7  = 16'b0110000000011000;
localparam [15:0] CHAR_0_8  = 16'b0110000000011000;
localparam [15:0] CHAR_0_9  = 16'b0110000000011000;
localparam [15:0] CHAR_0_10 = 16'b0011000000110000;
localparam [15:0] CHAR_0_11 = 16'b0011100001110000;
localparam [15:0] CHAR_0_12 = 16'b0001111111100000;
localparam [15:0] CHAR_0_13 = 16'b0000111111000000;
localparam [15:0] CHAR_0_14 = 16'b0000000000000000;
localparam [15:0] CHAR_0_15 = 16'b0000000000000000;

// 字符 '1' 的位图 (16x16)
localparam [15:0] CHAR_1_0  = 16'b0000000000000000;
localparam [15:0] CHAR_1_1  = 16'b0000001100000000;
localparam [15:0] CHAR_1_2  = 16'b0000011100000000;
localparam [15:0] CHAR_1_3  = 16'b0000111100000000;
localparam [15:0] CHAR_1_4  = 16'b0001101100000000;
localparam [15:0] CHAR_1_5  = 16'b0011001100000000;
localparam [15:0] CHAR_1_6  = 16'b0000001100000000;
localparam [15:0] CHAR_1_7  = 16'b0000001100000000;
localparam [15:0] CHAR_1_8  = 16'b0000001100000000;
localparam [15:0] CHAR_1_9  = 16'b0000001100000000;
localparam [15:0] CHAR_1_10 = 16'b0000001100000000;
localparam [15:0] CHAR_1_11 = 16'b0000001100000000;
localparam [15:0] CHAR_1_12 = 16'b0001111111100000;
localparam [15:0] CHAR_1_13 = 16'b0001111111100000;
localparam [15:0] CHAR_1_14 = 16'b0000000000000000;
localparam [15:0] CHAR_1_15 = 16'b0000000000000000;

// 字符 '2' 的位图 (16x16)
localparam [15:0] CHAR_2_0  = 16'b0000000000000000;
localparam [15:0] CHAR_2_1  = 16'b0001111111000000;
localparam [15:0] CHAR_2_2  = 16'b0011111111100000;
localparam [15:0] CHAR_2_3  = 16'b0111000001110000;
localparam [15:0] CHAR_2_4  = 16'b0110000000110000;
localparam [15:0] CHAR_2_5  = 16'b0000000000110000;
localparam [15:0] CHAR_2_6  = 16'b0000000001100000;
localparam [15:0] CHAR_2_7  = 16'b0000000011000000;
localparam [15:0] CHAR_2_8  = 16'b0000000110000000;
localparam [15:0] CHAR_2_9  = 16'b0000001100000000;
localparam [15:0] CHAR_2_10 = 16'b0000011000000000;
localparam [15:0] CHAR_2_11 = 16'b0000110000000000;
localparam [15:0] CHAR_2_12 = 16'b0011111111110000;
localparam [15:0] CHAR_2_13 = 16'b0011111111110000;
localparam [15:0] CHAR_2_14 = 16'b0000000000000000;
localparam [15:0] CHAR_2_15 = 16'b0000000000000000;

// 字符 '3' 的位图 (16x16)
localparam [15:0] CHAR_3_0  = 16'b0000000000000000;
localparam [15:0] CHAR_3_1  = 16'b0001111111000000;
localparam [15:0] CHAR_3_2  = 16'b0011111111100000;
localparam [15:0] CHAR_3_3  = 16'b0111000001110000;
localparam [15:0] CHAR_3_4  = 16'b0110000000110000;
localparam [15:0] CHAR_3_5  = 16'b0000000000110000;
localparam [15:0] CHAR_3_6  = 16'b0000000111100000;
localparam [15:0] CHAR_3_7  = 16'b0000000111100000;
localparam [15:0] CHAR_3_8  = 16'b0000000000110000;
localparam [15:0] CHAR_3_9  = 16'b0110000000110000;
localparam [15:0] CHAR_3_10 = 16'b0111000001110000;
localparam [15:0] CHAR_3_11 = 16'b0011111111100000;
localparam [15:0] CHAR_3_12 = 16'b0001111111000000;
localparam [15:0] CHAR_3_13 = 16'b0000000000000000;
localparam [15:0] CHAR_3_14 = 16'b0000000000000000;
localparam [15:0] CHAR_3_15 = 16'b0000000000000000;

// 字符 '4' 的位图 (16x16)
localparam [15:0] CHAR_4_0  = 16'b0000000000000000;
localparam [15:0] CHAR_4_1  = 16'b0000000011000000;
localparam [15:0] CHAR_4_2  = 16'b0000000111000000;
localparam [15:0] CHAR_4_3  = 16'b0000001111000000;
localparam [15:0] CHAR_4_4  = 16'b0000011011000000;
localparam [15:0] CHAR_4_5  = 16'b0000110011000000;
localparam [15:0] CHAR_4_6  = 16'b0001100011000000;
localparam [15:0] CHAR_4_7  = 16'b0011000011000000;
localparam [15:0] CHAR_4_8  = 16'b0111111111110000;
localparam [15:0] CHAR_4_9  = 16'b0111111111110000;
localparam [15:0] CHAR_4_10 = 16'b0000000011000000;
localparam [15:0] CHAR_4_11 = 16'b0000000011000000;
localparam [15:0] CHAR_4_12 = 16'b0000000011000000;
localparam [15:0] CHAR_4_13 = 16'b0000000011000000;
localparam [15:0] CHAR_4_14 = 16'b0000000000000000;
localparam [15:0] CHAR_4_15 = 16'b0000000000000000;

// 字符 '5' 的位图 (16x16)
localparam [15:0] CHAR_5_0  = 16'b0000000000000000;
localparam [15:0] CHAR_5_1  = 16'b0011111111110000;
localparam [15:0] CHAR_5_2  = 16'b0011111111110000;
localparam [15:0] CHAR_5_3  = 16'b0011000000000000;
localparam [15:0] CHAR_5_4  = 16'b0011000000000000;
localparam [15:0] CHAR_5_5  = 16'b0011111111000000;
localparam [15:0] CHAR_5_6  = 16'b0011111111100000;
localparam [15:0] CHAR_5_7  = 16'b0000000001110000;
localparam [15:0] CHAR_5_8  = 16'b0000000000110000;
localparam [15:0] CHAR_5_9  = 16'b0000000000110000;
localparam [15:0] CHAR_5_10 = 16'b0110000000110000;
localparam [15:0] CHAR_5_11 = 16'b0111000001110000;
localparam [15:0] CHAR_5_12 = 16'b0011111111100000;
localparam [15:0] CHAR_5_13 = 16'b0001111111000000;
localparam [15:0] CHAR_5_14 = 16'b0000000000000000;
localparam [15:0] CHAR_5_15 = 16'b0000000000000000;

// 字符 '6' 的位图 (16x16)
localparam [15:0] CHAR_6_0  = 16'b0000000000000000;
localparam [15:0] CHAR_6_1  = 16'b0000111111000000;
localparam [15:0] CHAR_6_2  = 16'b0001111111100000;
localparam [15:0] CHAR_6_3  = 16'b0011100001110000;
localparam [15:0] CHAR_6_4  = 16'b0011000000000000;
localparam [15:0] CHAR_6_5  = 16'b0110000000000000;
localparam [15:0] CHAR_6_6  = 16'b0110111111000000;
localparam [15:0] CHAR_6_7  = 16'b0111111111100000;
localparam [15:0] CHAR_6_8  = 16'b0111100001110000;
localparam [15:0] CHAR_6_9  = 16'b0110000000110000;
localparam [15:0] CHAR_6_10 = 16'b0110000000110000;
localparam [15:0] CHAR_6_11 = 16'b0011000001110000;
localparam [15:0] CHAR_6_12 = 16'b0011111111100000;
localparam [15:0] CHAR_6_13 = 16'b0000111111000000;
localparam [15:0] CHAR_6_14 = 16'b0000000000000000;
localparam [15:0] CHAR_6_15 = 16'b0000000000000000;

// 字符 '7' 的位图 (16x16)
localparam [15:0] CHAR_7_0  = 16'b0000000000000000;
localparam [15:0] CHAR_7_1  = 16'b0111111111110000;
localparam [15:0] CHAR_7_2  = 16'b0111111111110000;
localparam [15:0] CHAR_7_3  = 16'b0000000000110000;
localparam [15:0] CHAR_7_4  = 16'b0000000001100000;
localparam [15:0] CHAR_7_5  = 16'b0000000011000000;
localparam [15:0] CHAR_7_6  = 16'b0000000110000000;
localparam [15:0] CHAR_7_7  = 16'b0000001100000000;
localparam [15:0] CHAR_7_8  = 16'b0000011000000000;
localparam [15:0] CHAR_7_9  = 16'b0000110000000000;
localparam [15:0] CHAR_7_10 = 16'b0001100000000000;
localparam [15:0] CHAR_7_11 = 16'b0011000000000000;
localparam [15:0] CHAR_7_12 = 16'b0011000000000000;
localparam [15:0] CHAR_7_13 = 16'b0011000000000000;
localparam [15:0] CHAR_7_14 = 16'b0000000000000000;
localparam [15:0] CHAR_7_15 = 16'b0000000000000000;

// 字符 '8' 的位图 (16x16)
localparam [15:0] CHAR_8_0  = 16'b0000000000000000;
localparam [15:0] CHAR_8_1  = 16'b0000111111000000;
localparam [15:0] CHAR_8_2  = 16'b0001111111100000;
localparam [15:0] CHAR_8_3  = 16'b0011100001110000;
localparam [15:0] CHAR_8_4  = 16'b0011000000110000;
localparam [15:0] CHAR_8_5  = 16'b0011000000110000;
localparam [15:0] CHAR_8_6  = 16'b0001111111100000;
localparam [15:0] CHAR_8_7  = 16'b0001111111100000;
localparam [15:0] CHAR_8_8  = 16'b0011000000110000;
localparam [15:0] CHAR_8_9  = 16'b0110000000011000;
localparam [15:0] CHAR_8_10 = 16'b0110000000011000;
localparam [15:0] CHAR_8_11 = 16'b0011000000110000;
localparam [15:0] CHAR_8_12 = 16'b0011111111110000;
localparam [15:0] CHAR_8_13 = 16'b0001111111100000;
localparam [15:0] CHAR_8_14 = 16'b0000000000000000;
localparam [15:0] CHAR_8_15 = 16'b0000000000000000;

// 字符 '9' 的位图 (16x16)
localparam [15:0] CHAR_9_0  = 16'b0000000000000000;
localparam [15:0] CHAR_9_1  = 16'b0000111111000000;
localparam [15:0] CHAR_9_2  = 16'b0001111111100000;
localparam [15:0] CHAR_9_3  = 16'b0011100001110000;
localparam [15:0] CHAR_9_4  = 16'b0011000000110000;
localparam [15:0] CHAR_9_5  = 16'b0011000000110000;
localparam [15:0] CHAR_9_6  = 16'b0011100001110000;
localparam [15:0] CHAR_9_7  = 16'b0001111111110000;
localparam [15:0] CHAR_9_8  = 16'b0000111110110000;
localparam [15:0] CHAR_9_9  = 16'b0000000000110000;
localparam [15:0] CHAR_9_10 = 16'b0000000001110000;
localparam [15:0] CHAR_9_11 = 16'b0011000001110000;
localparam [15:0] CHAR_9_12 = 16'b0011111111100000;
localparam [15:0] CHAR_9_13 = 16'b0001111111000000;
localparam [15:0] CHAR_9_14 = 16'b0000000000000000;
localparam [15:0] CHAR_9_15 = 16'b0000000000000000;

//// ==================== 固定频率测试 ====================
//// 测试不同的固定频率值
//localparam [10:0] TEST_FREQ_1 = 11'd87;   // 87kHz
//localparam [10:0] TEST_FREQ_2 = 11'd435;  // 435kHz  
//localparam [10:0] TEST_FREQ_3 = 11'd870;  // 870kHz
//localparam [10:0] TEST_FREQ_4 = 11'd1450; // 1450kHz

//// 选择要测试的频率（修改这个值来切换测试）
//wire [10:0] test_freq = TEST_FREQ_3;  // 测试870kHz


// 数字选择函数
function [15:0] get_digit_bitmap;
    input [3:0] digit;
    input [3:0] line;
    begin
        case(digit)
            4'd0: begin
                case(line)
                    4'd0:  get_digit_bitmap = CHAR_0_0;
                    4'd1:  get_digit_bitmap = CHAR_0_1;
                    4'd2:  get_digit_bitmap = CHAR_0_2;
                    4'd3:  get_digit_bitmap = CHAR_0_3;
                    4'd4:  get_digit_bitmap = CHAR_0_4;
                    4'd5:  get_digit_bitmap = CHAR_0_5;
                    4'd6:  get_digit_bitmap = CHAR_0_6;
                    4'd7:  get_digit_bitmap = CHAR_0_7;
                    4'd8:  get_digit_bitmap = CHAR_0_8;
                    4'd9:  get_digit_bitmap = CHAR_0_9;
                    4'd10: get_digit_bitmap = CHAR_0_10;
                    4'd11: get_digit_bitmap = CHAR_0_11;
                    4'd12: get_digit_bitmap = CHAR_0_12;
                    4'd13: get_digit_bitmap = CHAR_0_13;
                    4'd14: get_digit_bitmap = CHAR_0_14;
                    4'd15: get_digit_bitmap = CHAR_0_15;
                endcase
            end
            4'd1: begin
                case(line)
                    4'd0:  get_digit_bitmap = CHAR_1_0;
                    4'd1:  get_digit_bitmap = CHAR_1_1;
                    4'd2:  get_digit_bitmap = CHAR_1_2;
                    4'd3:  get_digit_bitmap = CHAR_1_3;
                    4'd4:  get_digit_bitmap = CHAR_1_4;
                    4'd5:  get_digit_bitmap = CHAR_1_5;
                    4'd6:  get_digit_bitmap = CHAR_1_6;
                    4'd7:  get_digit_bitmap = CHAR_1_7;
                    4'd8:  get_digit_bitmap = CHAR_1_8;
                    4'd9:  get_digit_bitmap = CHAR_1_9;
                    4'd10: get_digit_bitmap = CHAR_1_10;
                    4'd11: get_digit_bitmap = CHAR_1_11;
                    4'd12: get_digit_bitmap = CHAR_1_12;
                    4'd13: get_digit_bitmap = CHAR_1_13;
                    4'd14: get_digit_bitmap = CHAR_1_14;
                    4'd15: get_digit_bitmap = CHAR_1_15;
                endcase
            end
            4'd2: begin
                case(line)
                    4'd0:  get_digit_bitmap = CHAR_2_0;
                    4'd1:  get_digit_bitmap = CHAR_2_1;
                    4'd2:  get_digit_bitmap = CHAR_2_2;
                    4'd3:  get_digit_bitmap = CHAR_2_3;
                    4'd4:  get_digit_bitmap = CHAR_2_4;
                    4'd5:  get_digit_bitmap = CHAR_2_5;
                    4'd6:  get_digit_bitmap = CHAR_2_6;
                    4'd7:  get_digit_bitmap = CHAR_2_7;
                    4'd8:  get_digit_bitmap = CHAR_2_8;
                    4'd9:  get_digit_bitmap = CHAR_2_9;
                    4'd10: get_digit_bitmap = CHAR_2_10;
                    4'd11: get_digit_bitmap = CHAR_2_11;
                    4'd12: get_digit_bitmap = CHAR_2_12;
                    4'd13: get_digit_bitmap = CHAR_2_13;
                    4'd14: get_digit_bitmap = CHAR_2_14;
                    4'd15: get_digit_bitmap = CHAR_2_15;
                endcase
            end
            4'd3: begin
                case(line)
                    4'd0:  get_digit_bitmap = CHAR_3_0;
                    4'd1:  get_digit_bitmap = CHAR_3_1;
                    4'd2:  get_digit_bitmap = CHAR_3_2;
                    4'd3:  get_digit_bitmap = CHAR_3_3;
                    4'd4:  get_digit_bitmap = CHAR_3_4;
                    4'd5:  get_digit_bitmap = CHAR_3_5;
                    4'd6:  get_digit_bitmap = CHAR_3_6;
                    4'd7:  get_digit_bitmap = CHAR_3_7;
                    4'd8:  get_digit_bitmap = CHAR_3_8;
                    4'd9:  get_digit_bitmap = CHAR_3_9;
                    4'd10: get_digit_bitmap = CHAR_3_10;
                    4'd11: get_digit_bitmap = CHAR_3_11;
                    4'd12: get_digit_bitmap = CHAR_3_12;
                    4'd13: get_digit_bitmap = CHAR_3_13;
                    4'd14: get_digit_bitmap = CHAR_3_14;
                    4'd15: get_digit_bitmap = CHAR_3_15;
                endcase
            end
            4'd4: begin
                case(line)
                    4'd0:  get_digit_bitmap = CHAR_4_0;
                    4'd1:  get_digit_bitmap = CHAR_4_1;
                    4'd2:  get_digit_bitmap = CHAR_4_2;
                    4'd3:  get_digit_bitmap = CHAR_4_3;
                    4'd4:  get_digit_bitmap = CHAR_4_4;
                    4'd5:  get_digit_bitmap = CHAR_4_5;
                    4'd6:  get_digit_bitmap = CHAR_4_6;
                    4'd7:  get_digit_bitmap = CHAR_4_7;
                    4'd8:  get_digit_bitmap = CHAR_4_8;
                    4'd9:  get_digit_bitmap = CHAR_4_9;
                    4'd10: get_digit_bitmap = CHAR_4_10;
                    4'd11: get_digit_bitmap = CHAR_4_11;
                    4'd12: get_digit_bitmap = CHAR_4_12;
                    4'd13: get_digit_bitmap = CHAR_4_13;
                    4'd14: get_digit_bitmap = CHAR_4_14;
                    4'd15: get_digit_bitmap = CHAR_4_15;
                endcase
            end
            4'd5: begin
                case(line)
                    4'd0:  get_digit_bitmap = CHAR_5_0;
                    4'd1:  get_digit_bitmap = CHAR_5_1;
                    4'd2:  get_digit_bitmap = CHAR_5_2;
                    4'd3:  get_digit_bitmap = CHAR_5_3;
                    4'd4:  get_digit_bitmap = CHAR_5_4;
                    4'd5:  get_digit_bitmap = CHAR_5_5;
                    4'd6:  get_digit_bitmap = CHAR_5_6;
                    4'd7:  get_digit_bitmap = CHAR_5_7;
                    4'd8:  get_digit_bitmap = CHAR_5_8;
                    4'd9:  get_digit_bitmap = CHAR_5_9;
                    4'd10: get_digit_bitmap = CHAR_5_10;
                    4'd11: get_digit_bitmap = CHAR_5_11;
                    4'd12: get_digit_bitmap = CHAR_5_12;
                    4'd13: get_digit_bitmap = CHAR_5_13;
                    4'd14: get_digit_bitmap = CHAR_5_14;
                    4'd15: get_digit_bitmap = CHAR_5_15;
                endcase
            end
            4'd6: begin
                case(line)
                    4'd0:  get_digit_bitmap = CHAR_6_0;
                    4'd1:  get_digit_bitmap = CHAR_6_1;
                    4'd2:  get_digit_bitmap = CHAR_6_2;
                    4'd3:  get_digit_bitmap = CHAR_6_3;
                    4'd4:  get_digit_bitmap = CHAR_6_4;
                    4'd5:  get_digit_bitmap = CHAR_6_5;
                    4'd6:  get_digit_bitmap = CHAR_6_6;
                    4'd7:  get_digit_bitmap = CHAR_6_7;
                    4'd8:  get_digit_bitmap = CHAR_6_8;
                    4'd9:  get_digit_bitmap = CHAR_6_9;
                    4'd10: get_digit_bitmap = CHAR_6_10;
                    4'd11: get_digit_bitmap = CHAR_6_11;
                    4'd12: get_digit_bitmap = CHAR_6_12;
                    4'd13: get_digit_bitmap = CHAR_6_13;
                    4'd14: get_digit_bitmap = CHAR_6_14;
                    4'd15: get_digit_bitmap = CHAR_6_15;
                endcase
            end
            4'd7: begin
                case(line)
                    4'd0:  get_digit_bitmap = CHAR_7_0;
                    4'd1:  get_digit_bitmap = CHAR_7_1;
                    4'd2:  get_digit_bitmap = CHAR_7_2;
                    4'd3:  get_digit_bitmap = CHAR_7_3;
                    4'd4:  get_digit_bitmap = CHAR_7_4;
                    4'd5:  get_digit_bitmap = CHAR_7_5;
                    4'd6:  get_digit_bitmap = CHAR_7_6;
                    4'd7:  get_digit_bitmap = CHAR_7_7;
                    4'd8:  get_digit_bitmap = CHAR_7_8;
                    4'd9:  get_digit_bitmap = CHAR_7_9;
                    4'd10: get_digit_bitmap = CHAR_7_10;
                    4'd11: get_digit_bitmap = CHAR_7_11;
                    4'd12: get_digit_bitmap = CHAR_7_12;
                    4'd13: get_digit_bitmap = CHAR_7_13;
                    4'd14: get_digit_bitmap = CHAR_7_14;
                    4'd15: get_digit_bitmap = CHAR_7_15;
                endcase
            end
            4'd8: begin
                case(line)
                    4'd0:  get_digit_bitmap = CHAR_8_0;
                    4'd1:  get_digit_bitmap = CHAR_8_1;
                    4'd2:  get_digit_bitmap = CHAR_8_2;
                    4'd3:  get_digit_bitmap = CHAR_8_3;
                    4'd4:  get_digit_bitmap = CHAR_8_4;
                    4'd5:  get_digit_bitmap = CHAR_8_5;
                    4'd6:  get_digit_bitmap = CHAR_8_6;
                    4'd7:  get_digit_bitmap = CHAR_8_7;
                    4'd8:  get_digit_bitmap = CHAR_8_8;
                    4'd9:  get_digit_bitmap = CHAR_8_9;
                    4'd10: get_digit_bitmap = CHAR_8_10;
                    4'd11: get_digit_bitmap = CHAR_8_11;
                    4'd12: get_digit_bitmap = CHAR_8_12;
                    4'd13: get_digit_bitmap = CHAR_8_13;
                    4'd14: get_digit_bitmap = CHAR_8_14;
                    4'd15: get_digit_bitmap = CHAR_8_15;
                endcase
            end
            4'd9: begin
                case(line)
                    4'd0:  get_digit_bitmap = CHAR_9_0;
                    4'd1:  get_digit_bitmap = CHAR_9_1;
                    4'd2:  get_digit_bitmap = CHAR_9_2;
                    4'd3:  get_digit_bitmap = CHAR_9_3;
                    4'd4:  get_digit_bitmap = CHAR_9_4;
                    4'd5:  get_digit_bitmap = CHAR_9_5;
                    4'd6:  get_digit_bitmap = CHAR_9_6;
                    4'd7:  get_digit_bitmap = CHAR_9_7;
                    4'd8:  get_digit_bitmap = CHAR_9_8;
                    4'd9:  get_digit_bitmap = CHAR_9_9;
                    4'd10: get_digit_bitmap = CHAR_9_10;
                    4'd11: get_digit_bitmap = CHAR_9_11;
                    4'd12: get_digit_bitmap = CHAR_9_12;
                    4'd13: get_digit_bitmap = CHAR_9_13;
                    4'd14: get_digit_bitmap = CHAR_9_14;
                    4'd15: get_digit_bitmap = CHAR_9_15;
                endcase
            end
            default: get_digit_bitmap = 16'b0;
        endcase
    end
endfunction


// ==================== 内部信号 ====================
reg [4:0] state;
reg [23:0] delay_cnt;
reg [17:0] pixel_count;
reg delay_clear;
reg [2:0] step;
reg [7:0] spi_timeout;

// 在模块顶部添加这些变量声明
reg [10:0] char_x;
reg [4:0] char_y;
reg [2:0] char_num;
reg [15:0] char_line;
reg [10:0] char_x_vpp;
reg [3:0]  char_y_vpp;
reg [15:0] char_line_vpp;

// ========== 新增：FFT数据相关信号 ==========
reg [959:0] latched_fft_data;
reg fft_data_ready;
reg frame_displayed;  // 标记是否已经显示了一帧

// ==================== 主峰检测相关信号 ====================
reg [5:0] peak_bin;           // 主峰所在的bin索引
reg [15:0] peak_magnitude;    // 主峰幅值
wire [10:0] peak_freq;        // 主峰频率 (kHz)
wire [15:0] peak_mag_to_display;
wire [3:0] digit_0, digit_1, digit_2, digit_3; // 频率的四个数字
// 峰峰值数字信号定义
wire [3:0] mag_d4, mag_d3, mag_d2, mag_d1, mag_d0;

// ========== 主峰扫描状态 ==========
reg [5:0]  scan_index;       // 当前扫描的bin
reg [15:0] current_mag;      // 当前幅值
reg [15:0] max_mag_reg;      // 暂存最大幅值
reg [5:0]  max_bin_reg;      // 暂存最大索引
reg        scanning;         // 是否正在扫描


// 主峰频率计算
assign peak_freq = (peak_bin) * 7'd29;  // bin_index * 29kHz
//assign peak_mag_to_display = peak_magnitude;  // bin_index * 29kHz
assign peak_mag_to_display = real_peak_magnitude;  // 直接使用真实幅值

// ==================== 调试信号 ====================
wire [15:0] debug_peak_freq = peak_freq;  // 观察频率值
wire [5:0] debug_peak_bin = peak_bin;     // 观察bin值
reg [959:0] stable_fft_data;  // 稳定的FFT数据副本
// ========== 显示计算信号 ==========
wire [5:0] bin_index;
assign bin_index = (239 - x_pos) / 4;

// ==================== 坐标计算 ====================
wire [8:0] x_pos, y_pos;
wire [16:0] pixel_index = pixel_count[17:1];
wire [8:0] actual_x = 239 - x_pos;  // 反转X轴
wire [8:0] actual_y = y_pos;        // Y轴不变

assign x_pos = pixel_index % 9'd240;
assign y_pos = pixel_index / 9'd240;

// ==================== FFT幅值提取函数 - 60频点 ====================
function [15:0] get_fft_magnitude;
    input [5:0] bin_index;     // 0-59
    begin
        get_fft_magnitude = latched_fft_data[bin_index*16 +: 16];
    end
endfunction

// ==================== 修复的幅值到高度转换 ====================
function [8:0] magnitude_to_height;
    input [15:0] magnitude;
    begin
        // 将16位幅值映射到0-135像素高度范围
        // 新的幅值范围：50-12000 → 像素高度：3-135
        
        if (magnitude > 16'd10000) 
            magnitude_to_height = 9'd135;  // 最大高度
        else if (magnitude > 16'd8000) 
            magnitude_to_height = 9'd120;
        else if (magnitude > 16'd6000) 
            magnitude_to_height = 9'd100;
        else if (magnitude > 16'd4000) 
            magnitude_to_height = 9'd80;
        else if (magnitude > 16'd2000) 
            magnitude_to_height = 9'd60;
        else if (magnitude > 16'd1000) 
            magnitude_to_height = 9'd40;
        else if (magnitude > 16'd500) 
            magnitude_to_height = 9'd25;
        else if (magnitude > 16'd200) 
            magnitude_to_height = 9'd15;
        else if (magnitude > 16'd50) 
            magnitude_to_height = 9'd8;
        else 
            magnitude_to_height = 9'd3;    // 最小高度
    end
endfunction

// 统一的延时计数器
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        delay_cnt <= 24'd0;
    end else begin
        if (delay_clear) begin
            delay_cnt <= 24'd0;
        end else begin
            delay_cnt <= delay_cnt + 1'b1;
        end
    end
end

// SPI超时计数器
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        spi_timeout <= 8'd0;
    end else if (tx_req_o && !tx_done_i) begin
        spi_timeout <= spi_timeout + 1'b1;
    end else begin
        spi_timeout <= 8'd0;
    end
end

//// ==================== 固定频率测试 ====================
//// 测试不同的固定频率值
//localparam [15:0] TEST_MAG_0 = 16'd9;   // 87kHz
//localparam [15:0] TEST_MAG_1 = 16'd12;  // 435kHz  
//localparam [15:0] TEST_MAG_2 = 16'd345;  // 870kHz
//localparam [15:0] TEST_MAG_3 = 16'd6789; // 1450kHz
//localparam [15:0] TEST_MAG_4 = 16'd50789; // 1450kHz
//
//// 选择要测试的频率（修改这个值来切换测试）
//wire [15:0] test_peak_mag_to_display = TEST_MAG_4;  // 测试870kHz
//// ==================== 测试峰峰值数字分解逻辑（组合逻辑） ====================
//assign mag_d4 = (test_peak_mag_to_display >= 10000) ? (test_peak_mag_to_display / 10000) : 4'd0;
//assign mag_d3 = (test_peak_mag_to_display >= 1000)  ? ((test_peak_mag_to_display % 10000) / 1000) : 4'd0;
//assign mag_d2 = (test_peak_mag_to_display >= 100)   ? ((test_peak_mag_to_display % 1000) / 100)   : 4'd0;
//assign mag_d1 = (test_peak_mag_to_display >= 10)    ? ((test_peak_mag_to_display % 100) / 10)     : 4'd0;
//assign mag_d0 = test_peak_mag_to_display % 10;

// ==================== 频率数字分解逻辑（组合逻辑） ====================
assign digit_0 = (peak_freq >= 1000) ? (peak_freq / 1000) : 4'd0;
assign digit_1 = (peak_freq >= 100) ? ((peak_freq % 1000) / 100) : 4'd0;
assign digit_2 = (peak_freq >= 10) ? ((peak_freq % 100) / 10) : 4'd0;
assign digit_3 = peak_freq % 10;

//reg [15:0] scaled_vpp_x10;
//
//always @(*) begin
//    if (peak_mag_to_display <= 16'd5569) begin
//        scaled_vpp_x10 = 16'd68;  // 最小值6.8
//    end else if (peak_mag_to_display >= 16'd8061) begin
//        scaled_vpp_x10 = 16'd100; // 最大值10.0
//    end else begin
//        // 线性映射: 5569->68, 8061->100
//        scaled_vpp_x10 = ((peak_mag_to_display - 16'd5569) * 16'd32 / 16'd2492) + 16'd68;
//    end
//end

// ==================== 峰峰值数字分解逻辑（组合逻辑） ====================
// 使用校准表优化6.8-9.0范围内的显示精度
reg [15:0] calibrated_vpp_x10;

always @(*) begin
    case(peak_mag_to_display)
        // 6.8-7.0范围
        16'd5569: calibrated_vpp_x10 = 16'd68;  // 6.8
        16'd5600: calibrated_vpp_x10 = 16'd69;  // 6.9
        16'd5630: calibrated_vpp_x10 = 16'd70;  // 7.0
        
        // 7.0-7.5范围
        16'd5700: calibrated_vpp_x10 = 16'd71;  // 7.1
        16'd5750: calibrated_vpp_x10 = 16'd72;  // 7.2
        16'd5800: calibrated_vpp_x10 = 16'd73;  // 7.3
        16'd5850: calibrated_vpp_x10 = 16'd74;  // 7.4
        16'd5900: calibrated_vpp_x10 = 16'd75;  // 7.5
        
        // 7.5-8.0范围
        16'd5950: calibrated_vpp_x10 = 16'd76;  // 7.6
        16'd6000: calibrated_vpp_x10 = 16'd77;  // 7.7
        16'd6050: calibrated_vpp_x10 = 16'd78;  // 7.8
        16'd6100: calibrated_vpp_x10 = 16'd79;  // 7.9
        16'd6150: calibrated_vpp_x10 = 16'd80;  // 8.0
        
        // 8.0-8.5范围
        16'd6200: calibrated_vpp_x10 = 16'd81;  // 8.1
        16'd6250: calibrated_vpp_x10 = 16'd82;  // 8.2
        16'd6300: calibrated_vpp_x10 = 16'd83;  // 8.3
        16'd6350: calibrated_vpp_x10 = 16'd84;  // 8.4
        16'd6400: calibrated_vpp_x10 = 16'd85;  // 8.5
        
        // 8.5-9.0范围
        16'd6450: calibrated_vpp_x10 = 16'd86;  // 8.6
        16'd6500: calibrated_vpp_x10 = 16'd87;  // 8.7
        16'd6550: calibrated_vpp_x10 = 16'd88;  // 8.8
        16'd6600: calibrated_vpp_x10 = 16'd89;  // 8.9
        16'd6650: calibrated_vpp_x10 = 16'd90;  // 9.0
        
        // 超出校准范围，使用线性插值
        default: begin
            if (peak_mag_to_display < 16'd5569)
                calibrated_vpp_x10 = 16'd68;  // 最小值
            else if (peak_mag_to_display > 16'd8061)
                calibrated_vpp_x10 = 16'd100; // 最大值
            else
                // 线性插值
                calibrated_vpp_x10 = ((peak_mag_to_display - 16'd5569) * 16'd32 / 16'd2492) + 16'd68;
        end
    endcase
end

// 分解数字
assign mag_d2 = calibrated_vpp_x10 / 10;  // 十位 (整数部分)
assign mag_d0 = calibrated_vpp_x10 % 10;  // 个位 (小数部分)

//// 分解数字
//assign mag_d2 = scaled_vpp_x10 / 10;  // 十位 (整数部分: 6,7,8,9,10)
//assign mag_d0 = scaled_vpp_x10 % 10;  // 个位 (小数部分: 0-9)


// ==================== 峰峰值数字分解逻辑（组合逻辑） ====================
//assign mag_d4 = (peak_mag_to_display >= 10000) ? (peak_mag_to_display / 10000) : 4'd0;
//assign mag_d3 = (peak_mag_to_display >= 1000)  ? ((peak_mag_to_display % 10000) / 1000) : 4'd0;
//assign mag_d2 = (peak_mag_to_display >= 100)   ? ((peak_mag_to_display % 1000) / 100)   : 4'd0;
//assign mag_d1 = (peak_mag_to_display >= 10)    ? ((peak_mag_to_display % 100) / 10)     : 4'd0;
//assign mag_d0 = peak_mag_to_display % 10;


//// 测试用固定值
//assign mag_d4 = 4'd1;
//assign mag_d3 = 4'd2;
//assign mag_d2 = 4'd3;
//assign mag_d1 = 4'd4;
//assign mag_d0 = 4'd5;

//// ==================== 频率数字分解逻辑 ====================
//// 使用固定测试频率
//assign digit_0 = (test_freq >= 1000) ? (test_freq / 1000) : 4'd0;
//assign digit_1 = (test_freq >= 100) ? ((test_freq % 1000) / 100) : 4'd0;
//assign digit_2 = (test_freq >= 10) ? ((test_freq % 100) / 10) : 4'd0;
//assign digit_3 = test_freq % 10;


// ==================== 测试模式 ====================
reg [2:0] test_counter;
reg [10:0] test_freq;

//// 测试序列生成
//always @(posedge clk or negedge rst_n) begin
//    if (!rst_n) begin
//        test_counter <= 3'd0;
//    end else if (fft_data_valid) begin
//        test_counter <= test_counter + 1'b1;
//    end
//end
//
//// 测试频率序列
//always @(*) begin
//    case(test_counter)
//        3'd0: test_freq = 11'd29;    // bin 1: 29kHz
//        3'd1: test_freq = 11'd290;   // bin 10: 290kHz  
//        3'd2: test_freq = 11'd580;   // bin 20: 580kHz
//        3'd3: test_freq = 11'd870;   // bin 30: 870kHz
//        3'd4: test_freq = 11'd1160;  // bin 40: 1160kHz
//        3'd5: test_freq = 11'd1450;  // bin 50: 1450kHz
//        3'd6: test_freq = 11'd1711;  // bin 59: 1711kHz
//        default: test_freq = 11'd435; // bin 15: 435kHz
//    endcase
//end

//

//// 测试用固定值
//assign digit_0 = 4'd1;
//assign digit_1 = 4'd2;
//assign digit_2 = 4'd3;
//assign digit_3 = 4'd4;
reg[3:0]  local_y;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        state <= S_RESET_L;
        tx_req_o <= 1'b0;
        tx_data_o <= 8'h00;
        dc_o <= 1'b0;
        lcd_rst <= 1'b0;
        lcd_blk <= 1'b0;
        pixel_count <= 18'd0;
        delay_clear <= 1'b0;
        debug_state_o <= 5'd0;
        step <= 3'd0;
        latched_fft_data <= 960'd0;
        fft_data_ready <= 1'b0;
        frame_displayed <= 1'b0;
        stable_fft_data <= 960'd0;
        scanning <= 1'b0;
        // ========== 初始化主峰检测信号 ==========
        peak_bin <= 6'd0;
        peak_magnitude <= 16'd0;
        // 注意：digit_0, digit_1, digit_2, digit_3 现在由assign语句驱动，不需要在这里初始化
    end else begin
        tx_req_o <= 1'b0;
        delay_clear <= 1'b0;
        debug_state_o <= state;
       


// ========== 合并的主峰检测和波形识别逻辑 ==========
if (fft_data_valid && !frame_displayed) begin
    // 锁存新FFT数据（模拟频谱，用于显示）
    latched_fft_data <= fft_key_data;
    stable_fft_data <= fft_key_data;
    fft_data_ready <= 1'b1;
    
    // 直接使用从顶层传递的真实峰值信息
    peak_bin <= real_peak_bin;

    // ==================== 完整的波形识别逻辑 ====================
    // 提取前几个频点的幅值
    mag_bin0 <= fft_key_data[15:0];    // 基波
    mag_bin1 <= fft_key_data[31:16];   // 二次谐波
    mag_bin2 <= fft_key_data[47:32];   // 三次谐波
    mag_bin3 <= fft_key_data[63:48];   // 四次谐波
    
    // 计算谐波比例
    if (mag_bin0 > 0) begin
        harmonic_ratio_1 <= (mag_bin1 * 100) / mag_bin0;
        harmonic_ratio_2 <= (mag_bin2 * 100) / mag_bin0;
        harmonic_ratio_3 <= (mag_bin3 * 100) / mag_bin0;
    end else begin
        harmonic_ratio_1 <= 16'd0;
        harmonic_ratio_2 <= 16'd0;
        harmonic_ratio_3 <= 16'd0;
    end
    
    // 基于谐波特性的波形识别
    if (mag_bin0 > 1000) begin // 确保有足够强的信号
        // 正弦波: 主要能量在基波，谐波很小 (<5%)
        if (harmonic_ratio_1 < 5 && harmonic_ratio_2 < 3 && harmonic_ratio_3 < 2) begin
            wave_type <= WAVE_SINE;
            wave_detected <= 1'b1;
        end 
        // 方波: 奇次谐波较强，谐波衰减较慢
        else if (harmonic_ratio_1 > 20 && harmonic_ratio_2 > 10 && 
                 harmonic_ratio_1 < 60 && harmonic_ratio_2 < 40) begin
            wave_type <= WAVE_SQUARE;
            wave_detected <= 1'b1;
        end
        // 三角波: 谐波衰减较快，主要是奇次谐波
        else if (harmonic_ratio_1 > 5 && harmonic_ratio_1 < 25 && 
                 harmonic_ratio_2 > 1 && harmonic_ratio_2 < 15) begin
            wave_type <= WAVE_TRIANGLE;
            wave_detected <= 1'b1;
        end
        // 无法识别
        else begin
            wave_type <= WAVE_UNKNOWN;
            wave_detected <= 1'b0;
        end
    end else begin
        wave_type <= WAVE_UNKNOWN;
        wave_detected <= 1'b0;
    end
end


        case (state)
            S_RESET_L: begin
                lcd_rst <= 1'b0;
                lcd_blk <= 1'b0;
                frame_displayed <= 1'b0;  // 复位时清除显示标志
                fft_data_ready <= 1'b0;   // 复位时清除数据就绪标志
                if (delay_cnt >= (CLK_FREQ/1000 * 10)) begin
                    state <= S_RESET_H;
                    delay_clear <= 1'b1;
                end
            end
            
            S_RESET_H: begin
                lcd_rst <= 1'b1;
                if (delay_cnt >= (CLK_FREQ/1000 * 50)) begin
                    state <= S_SWRESET;
                    delay_clear <= 1'b1;
                    step <= 3'd0;
                end
            end
            
            S_SWRESET: begin
                if (step == 3'd0) begin
                    tx_data_o <= 8'h01;
                    dc_o <= 1'b0;
                    tx_req_o <= 1'b1;
                    step <= 3'd1;
                end else if ((step == 3'd1 && tx_done_i) || spi_timeout > 8'd200) begin
                    state <= S_SLPOUT;
                    delay_clear <= 1'b1;
                    step <= 3'd0;
                end
            end
            
            S_SLPOUT: begin
                if (delay_cnt >= (CLK_FREQ/1000 * 50)) begin
                    if (step == 3'd0) begin
                        tx_data_o <= 8'h11;
                        dc_o <= 1'b0;
                        tx_req_o <= 1'b1;
                        step <= 3'd1;
                    end else if ((step == 3'd1 && tx_done_i) || spi_timeout > 8'd200) begin
                        state <= S_COLMOD;
                        delay_clear <= 1'b1;
                        step <= 3'd0;
                    end
                end
            end
            
            S_COLMOD: begin
                case (step)
                    3'd0: begin
                        tx_data_o <= 8'h3A;
                        dc_o <= 1'b0;
                        tx_req_o <= 1'b1;
                        step <= 3'd1;
                    end
                    3'd1: begin
                        if (tx_done_i || spi_timeout > 8'd200) begin
                            tx_data_o <= 8'h55;
                            dc_o <= 1'b1;
                            tx_req_o <= 1'b1;
                            step <= 3'd2;
                        end
                    end
                    3'd2: begin
                        if (tx_done_i || spi_timeout > 8'd200) begin
                            state <= S_DISPON;
                            step <= 3'd0;
                        end
                    end
                endcase
            end
            
            S_DISPON: begin
                if (step == 3'd0) begin
                    tx_data_o <= 8'h29;
                    dc_o <= 1'b0;
                    tx_req_o <= 1'b1;
                    step <= 3'd1;
                end else if ((step == 3'd1 && tx_done_i) || spi_timeout > 8'd200) begin
                    state <= S_RAMWR;
                    lcd_blk <= 1'b1;
                    step <= 3'd0;
                end
            end
            
            S_RAMWR: begin
                if (step == 3'd0) begin
                    tx_data_o <= 8'h2C;
                    dc_o <= 1'b0;
                    tx_req_o <= 1'b1;
                    step <= 3'd1;
                end else if ((step == 3'd1 && tx_done_i) || spi_timeout > 8'd200) begin
                    state <= S_DRAW;
                    pixel_count <= 18'd0;
                    step <= 3'd0;
                end
            end
            
    // ==================== S_DRAW状态 ====================
// ==================== S_DRAW状态 ====================
S_DRAW: begin
    // =====================================
    // 显示锁存的FFT数据（单帧）
    // =====================================
    if (fft_data_ready) begin
        // 在指定区域显示三个波形图形，中间间隔2个字符
        // 正弦波显示区域
        // ===== 显示识别的波形图标（只点亮识别到的波形） =====
        // 正弦波显示区域
        if ((x_pos >= 139) && (x_pos < 155) && (y_pos >= 299) && (y_pos < 315)) begin
            local_y = y_pos - 299;
            // 根据识别结果决定是否点亮正弦波图标
//            if (wave_detected && wave_type == WAVE_SINE) begin
                // 点亮正弦波图标
                case(local_y)
                    4'd0:  tx_data_o <= SINE_0[x_pos-139] ? 8'b11111_111 : 8'b00000_000;
                    4'd1:  tx_data_o <= SINE_1[x_pos-139] ? 8'b11111_111 : 8'b00000_000;
                    4'd2:  tx_data_o <= SINE_2[x_pos-139] ? 8'b11111_111 : 8'b00000_000;
                    4'd3:  tx_data_o <= SINE_3[x_pos-139] ? 8'b11111_111 : 8'b00000_000;
                    4'd4:  tx_data_o <= SINE_4[x_pos-139] ? 8'b11111_111 : 8'b00000_000;
                    4'd5:  tx_data_o <= SINE_5[x_pos-139] ? 8'b11111_111 : 8'b00000_000;
                    4'd6:  tx_data_o <= SINE_6[x_pos-139] ? 8'b11111_111 : 8'b00000_000;
                    4'd7:  tx_data_o <= SINE_7[x_pos-139] ? 8'b11111_111 : 8'b00000_000;
                    4'd8:  tx_data_o <= SINE_8[x_pos-139] ? 8'b11111_111 : 8'b00000_000;
                    4'd9:  tx_data_o <= SINE_9[x_pos-139] ? 8'b11111_111 : 8'b00000_000;
                    4'd10: tx_data_o <= SINE_10[x_pos-139] ? 8'b11111_111 : 8'b00000_000;
                    4'd11: tx_data_o <= SINE_11[x_pos-139] ? 8'b11111_111 : 8'b00000_000;
                    4'd12: tx_data_o <= SINE_12[x_pos-139] ? 8'b11111_111 : 8'b00000_000;
                    4'd13: tx_data_o <= SINE_13[x_pos-139] ? 8'b11111_111 : 8'b00000_000;
                    4'd14: tx_data_o <= SINE_14[x_pos-139] ? 8'b11111_111 : 8'b00000_000;
                    4'd15: tx_data_o <= SINE_15[x_pos-139] ? 8'b11111_111 : 8'b00000_000;
                endcase
//            end else begin
//                // 不点亮，显示暗色图标
//                case(local_y)
//                    4'd0:  tx_data_o <= SINE_0[x_pos-139] ? 8'b00000_011 : 8'b00000_000;
//                    4'd1:  tx_data_o <= SINE_1[x_pos-139] ? 8'b00000_011 : 8'b00000_000;
//                    4'd2:  tx_data_o <= SINE_2[x_pos-139] ? 8'b00000_011 : 8'b00000_000;
//                    4'd3:  tx_data_o <= SINE_3[x_pos-139] ? 8'b00000_011 : 8'b00000_000;
//                    4'd4:  tx_data_o <= SINE_4[x_pos-139] ? 8'b00000_011 : 8'b00000_000;
//                    4'd5:  tx_data_o <= SINE_5[x_pos-139] ? 8'b00000_011 : 8'b00000_000;
//                    4'd6:  tx_data_o <= SINE_6[x_pos-139] ? 8'b00000_011 : 8'b00000_000;
//                    4'd7:  tx_data_o <= SINE_7[x_pos-139] ? 8'b00000_011 : 8'b00000_000;
//                    4'd8:  tx_data_o <= SINE_8[x_pos-139] ? 8'b00000_011 : 8'b00000_000;
//                    4'd9:  tx_data_o <= SINE_9[x_pos-139] ? 8'b00000_011 : 8'b00000_000;
//                    4'd10: tx_data_o <= SINE_10[x_pos-139] ? 8'b00000_011 : 8'b00000_000;
//                    4'd11: tx_data_o <= SINE_11[x_pos-139] ? 8'b00000_011 : 8'b00000_000;
//                    4'd12: tx_data_o <= SINE_12[x_pos-139] ? 8'b00000_011 : 8'b00000_000;
//                    4'd13: tx_data_o <= SINE_13[x_pos-139] ? 8'b00000_011 : 8'b00000_000;
//                    4'd14: tx_data_o <= SINE_14[x_pos-139] ? 8'b00000_011 : 8'b00000_000;
//                    4'd15: tx_data_o <= SINE_15[x_pos-139] ? 8'b00000_011 : 8'b00000_000;
//                endcase
//            end
        end
        // 方波显示区域
        else if ((x_pos >= 171) && (x_pos < 187) && (y_pos >= 299) && (y_pos < 315)) begin
            local_y = y_pos - 299;
            //if (wave_detected && wave_type == WAVE_SQUARE) begin
                // 点亮方波图标
                case(local_y)
                    4'd0:  tx_data_o <= SQUARE_0[x_pos-171] ? 8'b11111_111 : 8'b00000_000;
                    4'd1:  tx_data_o <= SQUARE_1[x_pos-171] ? 8'b11111_111 : 8'b00000_000;
                    4'd2:  tx_data_o <= SQUARE_2[x_pos-171] ? 8'b11111_111 : 8'b00000_000;
                    4'd3:  tx_data_o <= SQUARE_3[x_pos-171] ? 8'b11111_111 : 8'b00000_000;
                    4'd4:  tx_data_o <= SQUARE_4[x_pos-171] ? 8'b11111_111 : 8'b00000_000;
                    4'd5:  tx_data_o <= SQUARE_5[x_pos-171] ? 8'b11111_111 : 8'b00000_000;
                    4'd6:  tx_data_o <= SQUARE_6[x_pos-171] ? 8'b11111_111 : 8'b00000_000;
                    4'd7:  tx_data_o <= SQUARE_7[x_pos-171] ? 8'b11111_111 : 8'b00000_000;
                    4'd8:  tx_data_o <= SQUARE_8[x_pos-171] ? 8'b11111_111 : 8'b00000_000;
                    4'd9:  tx_data_o <= SQUARE_9[x_pos-171] ? 8'b11111_111 : 8'b00000_000;
                    4'd10: tx_data_o <= SQUARE_10[x_pos-171] ? 8'b11111_111 : 8'b00000_000;
                    4'd11: tx_data_o <= SQUARE_11[x_pos-171] ? 8'b11111_111 : 8'b00000_000;
                    4'd12: tx_data_o <= SQUARE_12[x_pos-171] ? 8'b11111_111 : 8'b00000_000;
                    4'd13: tx_data_o <= SQUARE_13[x_pos-171] ? 8'b11111_111 : 8'b00000_000;
                    4'd14: tx_data_o <= SQUARE_14[x_pos-171] ? 8'b11111_111 : 8'b00000_000;
                    4'd15: tx_data_o <= SQUARE_15[x_pos-171] ? 8'b11111_111 : 8'b00000_000;
                endcase
//            else begin
//                // 不点亮，显示暗色图标
//                case(local_y)
//                    4'd0:  tx_data_o <= SQUARE_0[x_pos-171] ? 8'b00000_011 : 8'b00000_000;
//                    4'd1:  tx_data_o <= SQUARE_1[x_pos-171] ? 8'b00000_011 : 8'b00000_000;
//                    4'd2:  tx_data_o <= SQUARE_2[x_pos-171] ? 8'b00000_011 : 8'b00000_000;
//                    4'd3:  tx_data_o <= SQUARE_3[x_pos-171] ? 8'b00000_011 : 8'b00000_000;
//                    4'd4:  tx_data_o <= SQUARE_4[x_pos-171] ? 8'b00000_011 : 8'b00000_000;
//                    4'd5:  tx_data_o <= SQUARE_5[x_pos-171] ? 8'b00000_011 : 8'b00000_000;
//                    4'd6:  tx_data_o <= SQUARE_6[x_pos-171] ? 8'b00000_011 : 8'b00000_000;
//                    4'd7:  tx_data_o <= SQUARE_7[x_pos-171] ? 8'b00000_011 : 8'b00000_000;
//                    4'd8:  tx_data_o <= SQUARE_8[x_pos-171] ? 8'b00000_011 : 8'b00000_000;
//                    4'd9:  tx_data_o <= SQUARE_9[x_pos-171] ? 8'b00000_011 : 8'b00000_000;
//                    4'd10: tx_data_o <= SQUARE_10[x_pos-171] ? 8'b00000_011 : 8'b00000_000;
//                    4'd11: tx_data_o <= SQUARE_11[x_pos-171] ? 8'b00000_011 : 8'b00000_000;
//                    4'd12: tx_data_o <= SQUARE_12[x_pos-171] ? 8'b00000_011 : 8'b00000_000;
//                    4'd13: tx_data_o <= SQUARE_13[x_pos-171] ? 8'b00000_011 : 8'b00000_000;
//                    4'd14: tx_data_o <= SQUARE_14[x_pos-171] ? 8'b00000_011 : 8'b00000_000;
//                    4'd15: tx_data_o <= SQUARE_15[x_pos-171] ? 8'b00000_011 : 8'b00000_000;
//                endcase
            
        end
        // 三角波显示区域
        else if ((x_pos >= 203) && (x_pos < 219) && (y_pos >= 299) && (y_pos < 315)) begin
            local_y = y_pos - 299;
//            if (wave_detected && wave_type == WAVE_TRIANGLE) begin
                // 点亮三角波图标
                case(local_y)
                    4'd0:  tx_data_o <= TRIANGLE_0[x_pos-203] ? 8'b11111_111 : 8'b00000_000;
                    4'd1:  tx_data_o <= TRIANGLE_1[x_pos-203] ? 8'b11111_111 : 8'b00000_000;
                    4'd2:  tx_data_o <= TRIANGLE_2[x_pos-203] ? 8'b11111_111 : 8'b00000_000;
                    4'd3:  tx_data_o <= TRIANGLE_3[x_pos-203] ? 8'b11111_111 : 8'b00000_000;
                    4'd4:  tx_data_o <= TRIANGLE_4[x_pos-203] ? 8'b11111_111 : 8'b00000_000;
                    4'd5:  tx_data_o <= TRIANGLE_5[x_pos-203] ? 8'b11111_111 : 8'b00000_000;
                    4'd6:  tx_data_o <= TRIANGLE_6[x_pos-203] ? 8'b11111_111 : 8'b00000_000;
                    4'd7:  tx_data_o <= TRIANGLE_7[x_pos-203] ? 8'b11111_111 : 8'b00000_000;
                    4'd8:  tx_data_o <= TRIANGLE_8[x_pos-203] ? 8'b11111_111 : 8'b00000_000;
                    4'd9:  tx_data_o <= TRIANGLE_9[x_pos-203] ? 8'b11111_111 : 8'b00000_000;
                    4'd10: tx_data_o <= TRIANGLE_10[x_pos-203] ? 8'b11111_111 : 8'b00000_000;
                    4'd11: tx_data_o <= TRIANGLE_11[x_pos-203] ? 8'b11111_111 : 8'b00000_000;
                    4'd12: tx_data_o <= TRIANGLE_12[x_pos-203] ? 8'b11111_111 : 8'b00000_000;
                    4'd13: tx_data_o <= TRIANGLE_13[x_pos-203] ? 8'b11111_111 : 8'b00000_000;
                    4'd14: tx_data_o <= TRIANGLE_14[x_pos-203] ? 8'b11111_111 : 8'b00000_000;
                    4'd15: tx_data_o <= TRIANGLE_15[x_pos-203] ? 8'b11111_111 : 8'b00000_000;
                endcase
//            end else begin
//                // 不点亮，显示暗色图标
//                case(local_y)
//                    4'd0:  tx_data_o <= TRIANGLE_0[x_pos-203] ? 8'b00000_011 : 8'b00000_000;
//                    4'd1:  tx_data_o <= TRIANGLE_1[x_pos-203] ? 8'b00000_011 : 8'b00000_000;
//                    4'd2:  tx_data_o <= TRIANGLE_2[x_pos-203] ? 8'b00000_011 : 8'b00000_000;
//                    4'd3:  tx_data_o <= TRIANGLE_3[x_pos-203] ? 8'b00000_011 : 8'b00000_000;
//                    4'd4:  tx_data_o <= TRIANGLE_4[x_pos-203] ? 8'b00000_011 : 8'b00000_000;
//                    4'd5:  tx_data_o <= TRIANGLE_5[x_pos-203] ? 8'b00000_011 : 8'b00000_000;
//                    4'd6:  tx_data_o <= TRIANGLE_6[x_pos-203] ? 8'b00000_011 : 8'b00000_000;
//                    4'd7:  tx_data_o <= TRIANGLE_7[x_pos-203] ? 8'b00000_011 : 8'b00000_000;
//                    4'd8:  tx_data_o <= TRIANGLE_8[x_pos-203] ? 8'b00000_011 : 8'b00000_000;
//                    4'd9:  tx_data_o <= TRIANGLE_9[x_pos-203] ? 8'b00000_011 : 8'b00000_000;
//                    4'd10: tx_data_o <= TRIANGLE_10[x_pos-203] ? 8'b00000_011 : 8'b00000_000;
//                    4'd11: tx_data_o <= TRIANGLE_11[x_pos-203] ? 8'b00000_011 : 8'b00000_000;
//                    4'd12: tx_data_o <= TRIANGLE_12[x_pos-203] ? 8'b00000_011 : 8'b00000_000;
//                    4'd13: tx_data_o <= TRIANGLE_13[x_pos-203] ? 8'b00000_011 : 8'b00000_000;
//                    4'd14: tx_data_o <= TRIANGLE_14[x_pos-203] ? 8'b00000_011 : 8'b00000_000;
//                    4'd15: tx_data_o <= TRIANGLE_15[x_pos-203] ? 8'b00000_011 : 8'b00000_000;
//                endcase
//            end
        end

        // ===== 显示主峰频率值 + kHz =====
        else if ((x_pos >= 104) && (x_pos < 240) && (y_pos >= 265) && (y_pos < 281)) begin
            char_x = x_pos - 104;
            char_y = 15-(y_pos - 265);

            // -------- 'z' 字符 (最右边) --------
            if (char_x < 16) begin
                case (char_y)
                    4'd0:  tx_data_o <= (CHAR_z_0[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd1:  tx_data_o <= (CHAR_z_1[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd2:  tx_data_o <= (CHAR_z_2[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd3:  tx_data_o <= (CHAR_z_3[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd4:  tx_data_o <= (CHAR_z_4[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd5:  tx_data_o <= (CHAR_z_5[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd6:  tx_data_o <= (CHAR_z_6[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd7:  tx_data_o <= (CHAR_z_7[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd8:  tx_data_o <= (CHAR_z_8[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd9:  tx_data_o <= (CHAR_z_9[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd10: tx_data_o <= (CHAR_z_10[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd11: tx_data_o <= (CHAR_z_11[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd12: tx_data_o <= (CHAR_z_12[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd13: tx_data_o <= (CHAR_z_13[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd14: tx_data_o <= (CHAR_z_14[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd15: tx_data_o <= (CHAR_z_15[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    default: tx_data_o <= 8'b00001_000;
                endcase
            end
            // -------- 'H' 字符 --------
            else if (char_x < 32) begin
                char_x = char_x - 16;
                case (char_y)
                    4'd0:  tx_data_o <= (CHAR_H_0[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd1:  tx_data_o <= (CHAR_H_1[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd2:  tx_data_o <= (CHAR_H_2[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd3:  tx_data_o <= (CHAR_H_3[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd4:  tx_data_o <= (CHAR_H_4[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd5:  tx_data_o <= (CHAR_H_5[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd6:  tx_data_o <= (CHAR_H_6[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd7:  tx_data_o <= (CHAR_H_7[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd8:  tx_data_o <= (CHAR_H_8[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd9:  tx_data_o <= (CHAR_H_9[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd10: tx_data_o <= (CHAR_H_10[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd11: tx_data_o <= (CHAR_H_11[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd12: tx_data_o <= (CHAR_H_12[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd13: tx_data_o <= (CHAR_H_13[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd14: tx_data_o <= (CHAR_H_14[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd15: tx_data_o <= (CHAR_H_15[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    default: tx_data_o <= 8'b00001_000;
                endcase
            end
            // -------- 'k' 字符 --------
            else if (char_x < 48) begin
                char_x = char_x - 32;
                case (char_y)
                    4'd0:  tx_data_o <= (CHAR_k_0[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd1:  tx_data_o <= (CHAR_k_1[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd2:  tx_data_o <= (CHAR_k_2[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd3:  tx_data_o <= (CHAR_k_3[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd4:  tx_data_o <= (CHAR_k_4[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd5:  tx_data_o <= (CHAR_k_5[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd6:  tx_data_o <= (CHAR_k_6[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd7:  tx_data_o <= (CHAR_k_7[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd8:  tx_data_o <= (CHAR_k_8[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd9:  tx_data_o <= (CHAR_k_9[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd10: tx_data_o <= (CHAR_k_10[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd11: tx_data_o <= (CHAR_k_11[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd12: tx_data_o <= (CHAR_k_12[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd13: tx_data_o <= (CHAR_k_13[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd14: tx_data_o <= (CHAR_k_14[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    4'd15: tx_data_o <= (CHAR_k_15[char_x]) ? 8'b11111_111 : 8'b00001_000;
                    default: tx_data_o <= 8'b00001_000;
                endcase
            end
            // -------- 个位 --------
            else if (char_x < 64) begin
                char_x = char_x - 48;
                char_line = get_digit_bitmap(digit_3, char_y);
                tx_data_o <= (char_line[char_x]) ? 8'b11111_111 : 8'b00001_000;
            end
            // -------- 十位 --------
            else if (char_x < 80) begin
                char_x = char_x - 64;
                char_line = get_digit_bitmap(digit_2, char_y);
                tx_data_o <= (char_line[char_x]) ? 8'b11111_111 : 8'b00001_000;
            end
            // -------- 百位 --------
            else if (char_x < 96) begin
                char_x = char_x - 80;
                char_line = get_digit_bitmap(digit_1, char_y);
                tx_data_o <= (char_line[char_x]) ? 8'b11111_111 : 8'b00001_000;
            end
            // -------- 千位 (最左边) --------
            else if (char_x < 112) begin
                char_x = char_x - 96;
                char_line = get_digit_bitmap(digit_0, char_y);
                tx_data_o <= (char_line[char_x]) ? 8'b11111_111 : 8'b00001_000;
            end else begin
                tx_data_o <= 8'b00001_000; // 文字外背景
            end
        end
 // ===== 显示主峰峰峰值 + Vpp =====
else if ((x_pos >= 104) && (x_pos <240) && (y_pos >= 245) && (y_pos < 261)) begin
    
    char_x_vpp = x_pos - 104;
    char_y_vpp = 15 - (y_pos - 245);

    // -------- 'p' 字符 (最右边) --------
    if (char_x_vpp < 16) begin
        case (char_y_vpp)
            4'd0:  tx_data_o <= (CHAR_p_0[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd1:  tx_data_o <= (CHAR_p_1[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd2:  tx_data_o <= (CHAR_p_2[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd3:  tx_data_o <= (CHAR_p_3[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd4:  tx_data_o <= (CHAR_p_4[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd5:  tx_data_o <= (CHAR_p_5[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd6:  tx_data_o <= (CHAR_p_6[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd7:  tx_data_o <= (CHAR_p_7[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd8:  tx_data_o <= (CHAR_p_8[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd9:  tx_data_o <= (CHAR_p_9[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd10: tx_data_o <= (CHAR_p_10[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd11: tx_data_o <= (CHAR_p_11[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd12: tx_data_o <= (CHAR_p_12[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd13: tx_data_o <= (CHAR_p_13[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd14: tx_data_o <= (CHAR_p_14[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd15: tx_data_o <= (CHAR_p_15[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            default: tx_data_o <= 8'b00001_000;
        endcase
    end
    // -------- 第二个 'p' 字符 --------
    else if (char_x_vpp < 32) begin
        case (char_y_vpp)
            4'd0:  tx_data_o <= (CHAR_p_0[char_x_vpp-16]) ? 8'b11111_111 : 8'b00001_000;
            4'd1:  tx_data_o <= (CHAR_p_1[char_x_vpp-16]) ? 8'b11111_111 : 8'b00001_000;
            4'd2:  tx_data_o <= (CHAR_p_2[char_x_vpp-16]) ? 8'b11111_111 : 8'b00001_000;
            4'd3:  tx_data_o <= (CHAR_p_3[char_x_vpp-16]) ? 8'b11111_111 : 8'b00001_000;
            4'd4:  tx_data_o <= (CHAR_p_4[char_x_vpp-16]) ? 8'b11111_111 : 8'b00001_000;
            4'd5:  tx_data_o <= (CHAR_p_5[char_x_vpp-16]) ? 8'b11111_111 : 8'b00001_000;
            4'd6:  tx_data_o <= (CHAR_p_6[char_x_vpp-16]) ? 8'b11111_111 : 8'b00001_000;
            4'd7:  tx_data_o <= (CHAR_p_7[char_x_vpp-16]) ? 8'b11111_111 : 8'b00001_000;
            4'd8:  tx_data_o <= (CHAR_p_8[char_x_vpp-16]) ? 8'b11111_111 : 8'b00001_000;
            4'd9:  tx_data_o <= (CHAR_p_9[char_x_vpp-16]) ? 8'b11111_111 : 8'b00001_000;
            4'd10: tx_data_o <= (CHAR_p_10[char_x_vpp-16]) ? 8'b11111_111 : 8'b00001_000;
            4'd11: tx_data_o <= (CHAR_p_11[char_x_vpp-16]) ? 8'b11111_111 : 8'b00001_000;
            4'd12: tx_data_o <= (CHAR_p_12[char_x_vpp-16]) ? 8'b11111_111 : 8'b00001_000;
            4'd13: tx_data_o <= (CHAR_p_13[char_x_vpp-16]) ? 8'b11111_111 : 8'b00001_000;
            4'd14: tx_data_o <= (CHAR_p_14[char_x_vpp-16]) ? 8'b11111_111 : 8'b00001_000;
            4'd15: tx_data_o <= (CHAR_p_15[char_x_vpp-16]) ? 8'b11111_111 : 8'b00001_000;
            default: tx_data_o <= 8'b00001_000;
        endcase
    end
    // -------- 'V' 字符 --------
    else if (char_x_vpp < 48) begin
        case (char_y_vpp)
            4'd0:  tx_data_o <= (CHAR_V_0[char_x_vpp-32]) ? 8'b11111_111 : 8'b00001_000;
            4'd1:  tx_data_o <= (CHAR_V_1[char_x_vpp-32]) ? 8'b11111_111 : 8'b00001_000;
            4'd2:  tx_data_o <= (CHAR_V_2[char_x_vpp-32]) ? 8'b11111_111 : 8'b00001_000;
            4'd3:  tx_data_o <= (CHAR_V_3[char_x_vpp-32]) ? 8'b11111_111 : 8'b00001_000;
            4'd4:  tx_data_o <= (CHAR_V_4[char_x_vpp-32]) ? 8'b11111_111 : 8'b00001_000;
            4'd5:  tx_data_o <= (CHAR_V_5[char_x_vpp-32]) ? 8'b11111_111 : 8'b00001_000;
            4'd6:  tx_data_o <= (CHAR_V_6[char_x_vpp-32]) ? 8'b11111_111 : 8'b00001_000;
            4'd7:  tx_data_o <= (CHAR_V_7[char_x_vpp-32]) ? 8'b11111_111 : 8'b00001_000;
            4'd8:  tx_data_o <= (CHAR_V_8[char_x_vpp-32]) ? 8'b11111_111 : 8'b00001_000;
            4'd9:  tx_data_o <= (CHAR_V_9[char_x_vpp-32]) ? 8'b11111_111 : 8'b00001_000;
            4'd10: tx_data_o <= (CHAR_V_10[char_x_vpp-32]) ? 8'b11111_111 : 8'b00001_000;
            4'd11: tx_data_o <= (CHAR_V_11[char_x_vpp-32]) ? 8'b11111_111 : 8'b00001_000;
            4'd12: tx_data_o <= (CHAR_V_12[char_x_vpp-32]) ? 8'b11111_111 : 8'b00001_000;
            4'd13: tx_data_o <= (CHAR_V_13[char_x_vpp-32]) ? 8'b11111_111 : 8'b00001_000;
            4'd14: tx_data_o <= (CHAR_V_14[char_x_vpp-32]) ? 8'b11111_111 : 8'b00001_000;
            4'd15: tx_data_o <= (CHAR_V_15[char_x_vpp-32]) ? 8'b11111_111 : 8'b00001_000;
            default: tx_data_o <= 8'b00001_000;
        endcase
    end
    // -------- 数字显示 --------
    else if (char_x_vpp < 64) begin
        char_x_vpp= char_x_vpp-48;
        char_line_vpp = get_digit_bitmap(mag_d0, char_y_vpp);
        tx_data_o <= (char_line_vpp[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
    end // -------- 小数点 '.' --------
    else if (char_x_vpp < 80) begin
        char_x_vpp = char_x_vpp - 64;
        case (char_y_vpp)
            4'd0:  tx_data_o <= (DOT_0[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd1:  tx_data_o <= (DOT_1[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd2:  tx_data_o <= (DOT_2[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd3:  tx_data_o <= (DOT_3[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd4:  tx_data_o <= (DOT_4[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd5:  tx_data_o <= (DOT_5[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd6:  tx_data_o <= (DOT_6[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd7:  tx_data_o <= (DOT_7[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd8:  tx_data_o <= (DOT_8[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd9:  tx_data_o <= (DOT_9[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd10: tx_data_o <= (DOT_10[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd11: tx_data_o <= (DOT_11[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd12: tx_data_o <= (DOT_12[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd13: tx_data_o <= (DOT_13[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd14: tx_data_o <= (DOT_14[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            4'd15: tx_data_o <= (DOT_15[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
            default: tx_data_o <= 8'b00001_000;
        endcase
    end else if (char_x_vpp < 96) begin
        char_x_vpp= char_x_vpp-80;
        char_line_vpp = get_digit_bitmap(mag_d2, char_y_vpp);
        tx_data_o <= (char_line_vpp[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
    end 
//        else if (char_x_vpp < 112) begin
//        char_x_vpp= char_x_vpp-96;
//        char_line_vpp = get_digit_bitmap(mag_d3, char_y_vpp);
//        tx_data_o <= (char_line_vpp[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
//    end else if (char_x_vpp < 128) begin
//        char_x_vpp= char_x_vpp-112;
//        char_line_vpp = get_digit_bitmap(mag_d4, char_y_vpp);
//        tx_data_o <= (char_line_vpp[char_x_vpp]) ? 8'b11111_111 : 8'b00001_000;
//    end 
     else begin
        tx_data_o <= 8'b00001_000;
    end
end


        // ===== 频谱显示 =====
        else if (bin_index < 60) begin
            if (y_pos < magnitude_to_height(get_fft_magnitude(bin_index))) begin
                if (bin_index < 20)
                    tx_data_o <= 8'b11100_000; // 低频红
                else if (bin_index < 40)
                    tx_data_o <= 8'b11111_100; // 中频黄
                else
                    tx_data_o <= 8'b00000_111; // 高频绿
            end else begin
                tx_data_o <= 8'b00001_000;
            end
        end else begin
            tx_data_o <= 8'b00001_000;
        end
    end else begin
        // 无FFT数据：显示等待图案
        if ((x_pos > 80) && (x_pos < 160) && (y_pos > 100) && (y_pos < 220))
            tx_data_o <= 8'b11111_100;
        else
            tx_data_o <= 8'b00001_000;
    end

    // 状态结尾
    dc_o <= 1'b1;
    tx_req_o <= 1'b1;
    if (tx_done_i) begin
        pixel_count <= pixel_count + 1'b1;
        if (pixel_count >= 18'd153599) begin
            state <=S_DONE;
            frame_displayed <= 1'b1;
        end
    end
end
            
            S_DONE: begin
                // 保持显示当前帧，不刷新
                // 可以通过复位来重新显示新数据
            end
        endcase
    end
end

endmodule