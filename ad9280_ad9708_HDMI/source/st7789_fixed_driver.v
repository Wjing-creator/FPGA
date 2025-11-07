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

// ==================== 内部信号 ====================
reg [4:0] state;
reg [23:0] delay_cnt;
reg [15:0] pixel_count;
reg delay_clear;
reg send_cmd;
reg [2:0] step;
reg [7:0] spi_timeout;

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

// SPI超时计数器 - 防止卡在SPI等待
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        spi_timeout <= 8'd0;
    end else if (tx_req_o && !tx_done_i) begin
        spi_timeout <= spi_timeout + 1'b1;
    end else begin
        spi_timeout <= 8'd0;
    end
end

// 主状态机 - 修复状态4卡住问题
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        state <= S_RESET_L;
        tx_req_o <= 1'b0;
        tx_data_o <= 8'h00;
        dc_o <= 1'b0;
        lcd_rst <= 1'b0;
        lcd_blk <= 1'b0;
        pixel_count <= 16'd0;
        delay_clear <= 1'b0;
        send_cmd <= 1'b0;
        debug_state_o <= 5'd0;
        step <= 3'd0;
    end else begin
        tx_req_o <= 1'b0;
        delay_clear <= 1'b0;
        debug_state_o <= state;
        
        case (state)
            S_RESET_L: begin
                lcd_rst <= 1'b0;
                lcd_blk <= 1'b0;
                if (delay_cnt >= (CLK_FREQ/1000 * 10)) begin // 10ms低电平
                    state <= S_RESET_H;
                    delay_clear <= 1'b1;
                end
            end
            
            S_RESET_H: begin
                lcd_rst <= 1'b1;
                if (delay_cnt >= (CLK_FREQ/1000 * 50)) begin // 缩短到50ms
                    state <= S_SWRESET;
                    delay_clear <= 1'b1;
                    step <= 3'd0;
                end
            end
            
            S_SWRESET: begin
                if (step == 3'd0) begin
                    tx_data_o <= 8'h01; // 软件复位
                    dc_o <= 1'b0;
                    tx_req_o <= 1'b1;
                    step <= 3'd1;
                end else if ((step == 3'd1 && tx_done_i) || spi_timeout > 8'd200) begin
                    // 正常完成或超时都进入下一状态
                    state <= S_SLPOUT;
                    delay_clear <= 1'b1;
                    step <= 3'd0;
                end
            end
            
            S_SLPOUT: begin
                if (delay_cnt >= (CLK_FREQ/1000 * 50)) begin // 缩短到50ms
                    if (step == 3'd0) begin
                        tx_data_o <= 8'h11; // 睡眠退出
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
                // 关键修复：简化状态4的逻辑，移除复杂的延时条件
                case (step)
                    3'd0: begin
                        tx_data_o <= 8'h3A; // 颜色模式设置命令
                        dc_o <= 1'b0;
                        tx_req_o <= 1'b1;
                        step <= 3'd1;
                    end
                    3'd1: begin
                        if (tx_done_i || spi_timeout > 8'd200) begin
                            tx_data_o <= 8'h55; // RGB565数据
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
                    tx_data_o <= 8'h29; // 显示开启
                    dc_o <= 1'b0;
                    tx_req_o <= 1'b1;
                    step <= 3'd1;
                end else if ((step == 3'd1 && tx_done_i) || spi_timeout > 8'd200) begin
                    state <= S_RAMWR;
                    lcd_blk <= 1'b1; // 开启背光
                    step <= 3'd0;
                end
            end
            
            S_RAMWR: begin
                if (step == 3'd0) begin
                    tx_data_o <= 8'h2C; // 内存写入
                    dc_o <= 1'b0;
                    tx_req_o <= 1'b1;
                    step <= 3'd1;
                end else if ((step == 3'd1 && tx_done_i) || spi_timeout > 8'd200) begin
                    state <= S_DRAW;
                    pixel_count <= 16'd0;
                    step <= 3'd0;
                end
            end
            
            S_DRAW: begin
                // 发送红色像素数据 (RGB565: 0xF800)
                tx_data_o <= (pixel_count[0]) ? 8'h00 : 8'hF8;
                dc_o <= 1'b1;
                tx_req_o <= 1'b1;
                
                if (tx_done_i) begin
                    if (pixel_count[0])
                        pixel_count <= pixel_count + 1'b1;
                    else
                        pixel_count <= pixel_count;
                    
                    if (pixel_count >= 16'd76799) // 240*320 = 76800像素，每个像素2字节
                        state <= S_DONE;
                end
            end
            
            S_DONE: begin
                // 保持红色屏幕
            end
        endcase
    end
end

endmodule