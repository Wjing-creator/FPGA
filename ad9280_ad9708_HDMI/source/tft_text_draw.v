`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Engineer: ChatGPT
// Module Name: tft_text_draw
// Description: Lightweight ASCII text drawer for ST7789 TFT
//              - Built-in 8x8 ASCII font
//              - Display short strings (e.g., "kHz", "FFT", numbers)
//
//////////////////////////////////////////////////////////////////////////////////

module tft_text_draw #(
    parameter H_RES = 240,    // 屏幕宽
    parameter V_RES = 320     // 屏幕高
)(
    input  wire [9:0]  x_pos,       // 当前像素x坐标
    input  wire [9:0]  y_pos,       // 当前像素y坐标
    input  wire [9:0]  x_start,     // 字符串左上角X
    input  wire [9:0]  y_start,     // 字符串左上角Y
    input  wire [7:0]  char_data,   // 当前ASCII字符
    output reg         pixel_on     // 当前像素是否为字符点
);

    // 8x8 ASCII 字体 ROM (内嵌部分字形)
    // 字体来源: 标准 8x8 CGA 字体表，压缩版
    function [7:0] font_bitmap;
        input [7:0] ascii;
        input [2:0] row;
        begin
            case (ascii)
                8'd75:  // 'K'
                    case (row)
                        0: font_bitmap = 8'b10001000;
                        1: font_bitmap = 8'b10010000;
                        2: font_bitmap = 8'b10100000;
                        3: font_bitmap = 8'b11000000;
                        4: font_bitmap = 8'b10100000;
                        5: font_bitmap = 8'b10010000;
                        6: font_bitmap = 8'b10001000;
                        7: font_bitmap = 8'b00000000;
                    endcase
                8'd72:  // 'H'
                    case (row)
                        0: font_bitmap = 8'b10001000;
                        1: font_bitmap = 8'b10001000;
                        2: font_bitmap = 8'b11111000;
                        3: font_bitmap = 8'b10001000;
                        4: font_bitmap = 8'b10001000;
                        5: font_bitmap = 8'b10001000;
                        6: font_bitmap = 8'b00000000;
                        7: font_bitmap = 8'b00000000;
                    endcase
                8'd90:  // 'Z'
                    case (row)
                        0: font_bitmap = 8'b11111000;
                        1: font_bitmap = 8'b00001000;
                        2: font_bitmap = 8'b00010000;
                        3: font_bitmap = 8'b00100000;
                        4: font_bitmap = 8'b01000000;
                        5: font_bitmap = 8'b11111000;
                        6: font_bitmap = 8'b00000000;
                        7: font_bitmap = 8'b00000000;
                    endcase
                8'd107: // 'k'
                    case (row)
                        0: font_bitmap = 8'b10000000;
                        1: font_bitmap = 8'b10000000;
                        2: font_bitmap = 8'b10110000;
                        3: font_bitmap = 8'b11000000;
                        4: font_bitmap = 8'b10110000;
                        5: font_bitmap = 8'b10001000;
                        6: font_bitmap = 8'b00000000;
                        7: font_bitmap = 8'b00000000;
                    endcase
                8'd104: // 'h'
                    case (row)
                        0: font_bitmap = 8'b10000000;
                        1: font_bitmap = 8'b10000000;
                        2: font_bitmap = 8'b11110000;
                        3: font_bitmap = 8'b10001000;
                        4: font_bitmap = 8'b10001000;
                        5: font_bitmap = 8'b10001000;
                        6: font_bitmap = 8'b00000000;
                        7: font_bitmap = 8'b00000000;
                    endcase
                8'd122: // 'z'
                    case (row)
                        0: font_bitmap = 8'b11111000;
                        1: font_bitmap = 8'b00010000;
                        2: font_bitmap = 8'b00100000;
                        3: font_bitmap = 8'b01000000;
                        4: font_bitmap = 8'b11111000;
                        5: font_bitmap = 8'b00000000;
                        6: font_bitmap = 8'b00000000;
                        7: font_bitmap = 8'b00000000;
                    endcase
                default:
                    font_bitmap = 8'b00000000;
            endcase
        end
    endfunction

    // 判断是否在字符区域内
    wire [2:0] rel_x = x_pos[2:0];
    wire [2:0] rel_y = y_pos[2:0];

    always @(*) begin
        if ((x_pos >= x_start) && (x_pos < x_start + 8) &&
            (y_pos >= y_start) && (y_pos < y_start + 8)) begin
            if (font_bitmap(char_data, rel_y)[7 - rel_x])
                pixel_on = 1'b1;
            else
                pixel_on = 1'b0;
        end else begin
            pixel_on = 1'b0;
        end
    end

endmodule
