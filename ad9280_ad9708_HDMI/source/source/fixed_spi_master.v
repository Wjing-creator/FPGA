`timescale 1ns / 1ps

module fixed_spi_master #(
    parameter CLK_DIV = 27  // 27MHz / 27 = 1MHz SPI时钟
)(
    input   wire        clk,            // 系统时钟
    input   wire        rst_n,          // 系统复位
    
    // 用户接口
    input   wire [7:0]  tx_data_i,      // 发送数据
    input   wire        tx_start_i,     // 发送启动
    output  reg         tx_done_o,      // 发送完成
    
    // SPI接口
    output  reg         spi_sclk,       // SPI时钟
    output  reg         spi_mosi,       // SPI数据输出
    output  reg         spi_cs          // SPI片选
);

// ==================== 内部信号 ====================
reg [7:0] shift_reg;
reg [2:0] bit_cnt;
reg [7:0] clk_div_cnt;
reg spi_active;
reg spi_clk_phase;

// SPI时钟分频 - 简化版本
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        clk_div_cnt <= 8'd0;
    end else begin
        if (spi_active) begin
            clk_div_cnt <= (clk_div_cnt == CLK_DIV - 1) ? 8'd0 : clk_div_cnt + 1'b1;
        end else begin
            clk_div_cnt <= 8'd0;
        end
    end
end

// SPI主状态机 - 修复版本
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        spi_active <= 1'b0;
        spi_sclk <= 1'b1;       // 模式3：空闲时高电平
        spi_cs <= 1'b1;
        spi_mosi <= 1'b1;
        shift_reg <= 8'd0;
        bit_cnt <= 3'd0;
        tx_done_o <= 1'b0;
        spi_clk_phase <= 1'b0;
    end else begin
        tx_done_o <= 1'b0;
        
        if (tx_start_i && !spi_active) begin
            // 开始新的传输
            spi_active <= 1'b1;
            spi_cs <= 1'b0;
            shift_reg <= tx_data_i;
            bit_cnt <= 3'd0;
            spi_sclk <= 1'b1;
            spi_clk_phase <= 1'b0;
        end else if (spi_active) begin
            // 在每个时钟分频周期切换SPI时钟
            if (clk_div_cnt == (CLK_DIV/2) - 1) begin
                if (!spi_clk_phase) begin
                    // 下降沿：数据切换
                    spi_sclk <= 1'b0;
                    spi_mosi <= shift_reg[7];  // 发送MSB
                    spi_clk_phase <= 1'b1;
                end
            end else if (clk_div_cnt == CLK_DIV - 1) begin
                if (spi_clk_phase) begin
                    // 上升沿：数据采样点
                    spi_sclk <= 1'b1;
                    shift_reg <= {shift_reg[6:0], 1'b0};  // 左移
                    spi_clk_phase <= 1'b0;
                    
                    if (bit_cnt == 3'd7) begin
                        // 8位发送完成
                        spi_active <= 1'b0;
                        spi_cs <= 1'b1;
                        tx_done_o <= 1'b1;
                    end else begin
                        bit_cnt <= bit_cnt + 1'b1;
                    end
                end
            end
        end
    end
end

endmodule