// ============================================================
// dri_st7789_min.v  — ST7789 240x320 SPI 最小自检版
// - 回归基础，从最简单的功能开始调试
// ============================================================
module dri_st7789 #(
  parameter integer CLK_HZ  = 29700000,
  parameter integer SCLK_HZ = 1000000  // 进一步降低SPI时钟频率
)(
  input  wire clk,
  input  wire rst_n,
  output reg  lcd_cs,
  output reg  lcd_dc,
  output reg  lcd_scl,
  output reg  lcd_sda,
  output reg  lcd_rst,
  output reg  lcd_blk
);

  // ---------------- SPI 分频 ----------------
  localparam integer DIV  = (CLK_HZ/(2*SCLK_HZ))<2 ? 2 : (CLK_HZ/(2*SCLK_HZ));
  localparam integer DIVW = $clog2(DIV);
  reg [DIVW-1:0] clkdiv;  
  wire tick = (clkdiv==0);
  
  always @(posedge clk or negedge rst_n)
    if(!rst_n) clkdiv<=0; 
    else clkdiv<=(clkdiv==DIV-1)?0:clkdiv+1;

  // ---------------- SPI 发送 1 字节 ----------------
  reg        tx_busy, tx_is_data, tx_go;
  reg [7:0]  tx_byte, sh;
  reg [3:0]  hc;
  
  always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
      tx_busy<=0; lcd_cs<=1; lcd_dc<=1; lcd_scl<=1; lcd_sda<=0; hc<=0; sh<=0;
    end else begin
      if(!tx_busy) begin
        lcd_scl<=1; lcd_cs<=1;
        if(tx_go) begin
          tx_busy<=1; sh<=tx_byte; hc<=0; lcd_dc<=tx_is_data; lcd_cs<=0;
        end
      end else if(tick) begin
        if(hc[0]==0) begin lcd_scl<=0; lcd_sda<=sh[7]; end
        else begin lcd_scl<=1; sh<={sh[6:0],1'b0}; end
        if(hc==4'd15) begin tx_busy<=0; lcd_cs<=1; end else hc<=hc+1;
      end
    end
  end
  
  task CMD(input [7:0] b); begin 
    tx_is_data<=1'b0; 
    tx_byte<=b; 
    tx_go<=1'b1; 
  end endtask
  
  task DAT(input [7:0] b); begin 
    tx_is_data<=1'b1; 
    tx_byte<=b; 
    tx_go<=1'b1; 
  end endtask

  // ---------------- ms 延时 ----------------
  localparam integer MS_TICKS=(CLK_HZ/1000);
  reg d_busy, d_req; 
  reg [15:0] d_ms; 
  reg [31:0] d_cnt, d_tar;
  
  always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin 
      d_busy<=0; 
      d_cnt<=0; 
    end else begin
      if(d_req && !d_busy) begin 
        d_busy<=1; 
        d_cnt<=0; 
        d_tar<=MS_TICKS*d_ms-1; 
      end else if(d_busy) begin 
        if(d_cnt>=d_tar) d_busy<=0; 
        else d_cnt<=d_cnt+1; 
      end
    end
  end

  // ---------------- 屏幕参数和颜色定义 ----------------
  localparam SCREEN_WIDTH  = 240;
  localparam SCREEN_HEIGHT = 320;
  localparam TOTAL_PIXELS  = SCREEN_WIDTH * SCREEN_HEIGHT;
  
  localparam [15:0] RED   = 16'hF800;
  localparam [15:0] GREEN = 16'h07E0;  
  localparam [15:0] BLUE  = 16'h001F;
  localparam [15:0] WHITE = 16'hFFFF;
  localparam [15:0] BLACK = 16'h0000;

  // ---------------- 主状态机 ----------------
  localparam  W=0, RSTL=1, RSTH=2, INIT=3, TEST_PATTERN=4, DELAY=5;
              
  reg [2:0] st;
  reg [7:0] step;
  reg [31:0] pixel_count; 
  reg ph; 
  reg [15:0] current_color;
  reg [15:0] current_x, current_y;

  // 上电延时
  reg [23:0] power_on_delay; 
  wire power_on_ready = (power_on_delay == 24'hFFFFFF);
  
  always @(posedge clk or negedge rst_n) 
    if(!rst_n) power_on_delay<=0; 
    else if(!power_on_ready) power_on_delay<=power_on_delay+1;

  // 设置窗口函数 - 使用不同的窗口设置进行测试
  task set_test_window(input [15:0] x_start, input [15:0] x_end, input [15:0] y_start, input [15:0] y_end);
    begin
      CMD(8'h2A);     // Column address set
      DAT(x_start[15:8]);  DAT(x_start[7:0]);
      DAT(x_end[15:8]);    DAT(x_end[7:0]);
      CMD(8'h2B);     // Row address set  
      DAT(y_start[15:8]);  DAT(y_start[7:0]);
      DAT(y_end[15:8]);    DAT(y_end[7:0]);
      CMD(8'h2C);     // Memory write
    end
  endtask

  always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
      st <= W; 
      lcd_rst <= 1; 
      lcd_blk <= 0; 
      step <= 0; 
      tx_go <= 0; 
      ph <= 0; 
      pixel_count <= 0; 
      current_color <= 16'h0000;
      current_x <= 0;
      current_y <= 0;
    end else begin
      tx_go <= 0;
      case(st)
        W:      if(power_on_ready) begin 
                  lcd_rst <= 0; 
                  d_ms <= 100;  // 延长复位时间
                  d_req <= 1; 
                  st <= RSTL; 
                end
        RSTL:   begin 
                  d_req <= 0; 
                  if(!d_busy) begin 
                    lcd_rst <= 1; 
                    d_ms <= 200;  // 延长复位后等待时间
                    d_req <= 1; 
                    st <= RSTH; 
                  end 
                end
        RSTH:   begin 
                  d_req <= 0; 
                  if(!d_busy) begin 
                    step <= 0; 
                    st <= INIT; 
                  end 
                end

        // 最简化的初始化序列
        INIT: if(!tx_busy) begin
          case(step)
            // 软复位
            0:  begin CMD(8'h01); step<=1; end                // SWRESET
            1:  begin d_ms<=200; d_req<=1; step<=2; end      // 延长等待时间
            2:  begin if(!d_busy) begin CMD(8'h11); step<=3; end end // SLPOUT
            3:  begin d_ms<=200; d_req<=1; step<=4; end      // 延长等待时间
            
            // 颜色模式设置
            4:  begin if(!d_busy) begin CMD(8'h3A); step<=5; end end // COLMOD
            5:  begin DAT(8'h55); step<=6; end                 // 16bpp
            
            // 显示方向设置 - 使用最简单的正常方向
            6:  begin CMD(8'h36); step<=7; end
            7:  begin DAT(8'h00); step<=8; end                // 正常方向
            
            // 开启显示
            8:  begin CMD(8'h29); step<=9; end                // DISPON
            9:  begin d_ms<=100; d_req<=1; step<=10; end
            default: begin 
                      step<=0; 
                      st<=TEST_PATTERN; 
                      lcd_blk<=1;
                    end
          endcase
        end

        // 测试模式 - 绘制简单的测试图案
        TEST_PATTERN: if(!tx_busy) begin
          case(step)
            // 测试1: 全屏红色
            0:  begin 
                  set_test_window(16'h0000, 16'h00EF, 16'h0000, 16'h013F);
                  current_color <= RED;
                  pixel_count <= 0;
                  step <= 1;
                end
            1:  begin 
                  if(pixel_count >= TOTAL_PIXELS) begin
                    d_ms <= 2000; 
                    d_req <= 1;
                    step <= 2;
                  end else if(!tx_busy) begin
                    if(!ph) begin 
                      DAT(current_color[15:8]); 
                      ph <= 1; 
                    end else begin 
                      DAT(current_color[7:0]);  
                      ph <= 0; 
                      pixel_count <= pixel_count + 1;
                    end
                  end
                end
            2:  begin 
                  d_req <= 0;
                  if(!d_busy) begin
                    step <= 3;
                  end
                end
                
            // 测试2: 全屏绿色
            3:  begin 
                  set_test_window(16'h0000, 16'h00EF, 16'h0000, 16'h013F);
                  current_color <= GREEN;
                  pixel_count <= 0;
                  step <= 4;
                end
            4:  begin 
                  if(pixel_count >= TOTAL_PIXELS) begin
                    d_ms <= 2000; 
                    d_req <= 1;
                    step <= 5;
                  end else if(!tx_busy) begin
                    if(!ph) begin 
                      DAT(current_color[15:8]); 
                      ph <= 1; 
                    end else begin 
                      DAT(current_color[7:0]);  
                      ph <= 0; 
                      pixel_count <= pixel_count + 1;
                    end
                  end
                end
            5:  begin 
                  d_req <= 0;
                  if(!d_busy) begin
                    step <= 6;
                  end
                end
                
            // 测试3: 全屏蓝色
            6:  begin 
                  set_test_window(16'h0000, 16'h00EF, 16'h0000, 16'h013F);
                  current_color <= BLUE;
                  pixel_count <= 0;
                  step <= 7;
                end
            7:  begin 
                  if(pixel_count >= TOTAL_PIXELS) begin
                    d_ms <= 2000; 
                    d_req <= 1;
                    step <= 8;
                  end else if(!tx_busy) begin
                    if(!ph) begin 
                      DAT(current_color[15:8]); 
                      ph <= 1; 
                    end else begin 
                      DAT(current_color[7:0]);  
                      ph <= 0; 
                      pixel_count <= pixel_count + 1;
                    end
                  end
                end
            8:  begin 
                  d_req <= 0;
                  if(!d_busy) begin
                    step <= 9;
                  end
                end
                
            // 测试4: 棋盘格图案
            9:  begin 
                  set_test_window(16'h0000, 16'h00EF, 16'h0000, 16'h013F);
                  pixel_count <= 0;
                  current_x <= 0;
                  current_y <= 0;
                  step <= 10;
                end
            10: begin 
                  if(pixel_count >= TOTAL_PIXELS) begin
                    d_ms <= 2000; 
                    d_req <= 1;
                    step <= 11;
                  end else if(!tx_busy) begin
                    // 棋盘格图案：根据坐标选择颜色
                    if((current_x[4] ^ current_y[4]) == 1'b0) begin
                      current_color <= WHITE;
                    end else begin
                      current_color <= BLACK;
                    end
                    
                    if(!ph) begin 
                      DAT(current_color[15:8]); 
                      ph <= 1; 
                    end else begin 
                      DAT(current_color[7:0]);  
                      ph <= 0; 
                      pixel_count <= pixel_count + 1;
                      
                      // 更新坐标
                      if(current_x == SCREEN_WIDTH-1) begin
                        current_x <= 0;
                        current_y <= current_y + 1;
                      end else begin
                        current_x <= current_x + 1;
                      end
                    end
                  end
                end
            11: begin 
                  d_req <= 0;
                  if(!d_busy) begin
                    step <= 0;  // 回到测试1，循环
                  end
                end
          endcase
        end

        default: st <= W;
      endcase
    end
  end
endmodule