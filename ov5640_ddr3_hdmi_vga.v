`timescale 1ns / 1ps

module ov5640_ddr3_hdmi_vga(
  //System clock reset
  input           clk50m        , //ϵͳʱ�����룬50MHz
  input           reset_n       , //��λ�źţ�����Ч
  //Key
  input           key           , //按键输入，用于切换显示模式
  //LED
  output [3:0]    led           ,

  //camera interface
  output          camera_sclk   ,
  inout           camera_sdat   ,
  input           camera_vsync  ,
  input           camera_href   ,
  input           camera_pclk   ,
  //output          camera_xclk   ,
  input  [7:0]    camera_data   ,

  //hdmi1 interface
  output          hdmi1_clk_p   ,
  output          hdmi1_clk_n   ,
  output [2:0]    hdmi1_dat_p   ,
  output [2:0]    hdmi1_dat_n   ,
  output          hdmi1_oe      ,
  //hdmi2 interface
  output          hdmi2_clk_p   ,
  output          hdmi2_clk_n   ,
  output [2:0]    hdmi2_dat_p   ,
  output [2:0]    hdmi2_dat_n   ,
  output          hdmi2_oe      ,
  //DDR3 Interface
  // Inouts
  inout  [15:0]   ddr3_dq       ,
  inout  [1:0]    ddr3_dqs_n    ,
  inout  [1:0]    ddr3_dqs_p    ,
  // Outputs      
  output [13:0]   ddr3_addr     ,
  output [2:0]    ddr3_ba       ,
  output          ddr3_ras_n    ,
  output          ddr3_cas_n    ,
  output          ddr3_we_n     ,
  output          ddr3_reset_n  ,
  output [0:0]    ddr3_ck_p     ,
  output [0:0]    ddr3_ck_n     ,
  output [0:0]    ddr3_cke      ,
  output [0:0]    ddr3_cs_n     ,
  output [1:0]    ddr3_dm       ,
  output [0:0]    ddr3_odt      ,   

	//vga output
  output  [23:0]  disp_rgb,  //vga�������
  output          disp_hs,   //vga��ͬ���ź�
  output          disp_vs,   //vga��ͬ���ź�
  output          disp_clk,  //vga����ʱ��
  output          disp_de   //vga����ʹ��

);
//Resolution_1280x720  ����ʱ��Ϊ74.25MHz
parameter DISP_WIDTH  = 1280;
parameter DISP_HEIGHT = 720;

//*********************************
//Internal connect
//*********************************
  //clock
  wire          pll_locked;
  wire          loc_clk50m;
  wire          loc_clk100m;
  wire          loc_clk24m;
  wire          loc_clk200m;
  wire          dvi_pll_locked;
  wire          pixelclk;
  wire          pixelclk5x;
  //reset
  wire          g_rst_p;
  //camera interface
  wire          camera_init_done;
  wire          pclk_bufg_o;
  wire [15:0]   image_data;
  wire          image_data_valid;
  wire          image_data_hs;
  wire          image_data_vs;
  //wr_fifo Interface
  wire          wrfifo_clr;
  wire          wrfifo_wren;
  wire [15:0]   wrfifo_din;
  //rd_fifo Interface
  wire          rdfifo_clr;
  wire          rdfifo_rden;
  wire [15 :0]  rdfifo_dout;
  //mig Interface 
  wire          ddr3_rst_n;
  wire          ddr3_init_done;
  //tft
  wire          frame_begin;

  wire [11:0]   disp_h_addr;
  wire [11:0]   disp_v_addr;
  wire          disp_data_req;
  wire [23:0]   disp_data;
  wire [7:0]    disp_red;
  wire [7:0]    disp_green;
  wire [7:0]    disp_blue;
  wire          disp_pclk;

  // Harris�ǵ����ź�
  wire          harris_result1;
  wire          harris_result2;
  wire [7:0]    harris_result_data;
  wire signed [15:0] o_fx;
  wire signed [15:0] o_fy;
  wire signed [31:0] o_Ix2;
  wire signed [31:0] o_Iy2;
  wire signed [31:0] o_Ixy;
  wire signed [31:0] o_det;	
  wire signed [31:0] o_trace;	
  wire signed [31:0] o_R;
  
  // �Ҷ�ͼ���ź�
  wire        gray_vsync;
  wire        gray_hs;
  wire        gray_href;  
  wire [7:0]  gray_data;
  wire [7:0]  rgb_red, rgb_green, rgb_blue;

  // ��˹�˲��ź�
  wire        gaussian_vsync;
  wire        gaussian_hsync;
  wire        gaussian_href;  
  wire [7:0]  gaussian_data;
  
  // Sobel���ߵ���ź�
  wire        sobel_vsync;
  wire        sobel_hsync;
  wire        sobel_href;
  wire [7:0]  sobel_data;
  wire signed [15:0] sobel_grad_x, sobel_grad_y; // Sobel梯度输出
  
  // 按键控制���ź�
  reg [3:0]   display_mode; // 0000:灰度, 0001:高斯, 0010:Sobel, 0011:Harris, 0100:Sobel上显示角点, 0101:二分屏1(灰度+高斯), 0110:二分屏2(Sobel+角点), 0111:二分屏3(Sobel角点显示+Harris), 1000:四分屏, 1001:四分屏2(右上角改为Sobel角点显示)
  // 按键去抖���ź�
  reg [19:0]  key_debounce_cnt;
  reg         key_prev;
  reg         key_pressed; // 按键有效信号

  // HDMI1��ʾ�����ź�
  reg [7:0]   hdmi1_red, hdmi1_green, hdmi1_blue;

  assign ddr3_rst_n = pll_locked;
  assign g_rst_p = (~ddr3_init_done)| (~dvi_pll_locked);

  // 按键去抖和模式切换逻辑
  always @(posedge pixelclk or negedge reset_n) begin
    if (!reset_n) begin
      key_debounce_cnt <= 20'd0;
      key_prev <= 1'b1; // 假设按键未按下时为高电平
      key_pressed <= 1'b0;
      display_mode <= 4'b0000; // ��ʼ��ʾ�Ҷ��棩
    end else begin
      // 检测按键变化
      if (key != key_prev) begin
        key_debounce_cnt <= 20'd0; // 重置去抖计数器
        key_prev <= key;
      end else begin
        // 按键稳定后进行去抖计数
        if (key_debounce_cnt < 20'hFFFFF) begin
          key_debounce_cnt <= key_debounce_cnt + 1;
        end
        
        // 按键按下并且稳定一段时间后产生有效信号
        if (key_debounce_cnt == 20'd500000 && !key) begin // 假设按键按下为低电平，约10ms去抖
          key_pressed <= 1'b1;
        end else begin
          key_pressed <= 1'b0;
        end
      end
      
      // 按键有效时切换显示模式
      if (key_pressed) begin
        if (display_mode == 4'b1001) begin
          display_mode <= 4'b0000; // 循环回到灰度模式
        end else begin
          display_mode <= display_mode + 1; // 循环切换模式：灰度 -> 高斯 -> Sobel -> Harris -> Sobel上显示角点 -> 二分屏1 -> 二分屏2 -> 二分屏3 -> 四分屏 -> 四分屏2 -> 灰度...
        end
      end
    end
  end

  assign led = {camera_init_done,ddr3_init_done,dvi_pll_locked,display_mode[0]}; // LED显示状态信息

  pll pll
  (
    // Clock out ports
    .clk_out1 (loc_clk50m   ), // output clk_out1
    .clk_out2 (loc_clk200m  ), // output clk_out2
    .clk_out3 (loc_clk100m  ), // output clk_out3
    .clk_out4 (loc_clk24m   ), // output clk_out3
    // Status and control signals
    .resetn   (reset_n      ), // input reset
    .locked   (pll_locked   ), // output locked
    // Clock in ports
    .clk_in1  (clk50m       )  // input clk_in1
  );

  dvi_pll dvi_pll
  (
    // Clock out ports
    .clk_out1(pixelclk       ),// output clk_out1
    .clk_out2(pixelclk5x     ),// output clk_out2
    // Status and control signals
    .resetn  (reset_n        ),// input reset
    .locked  (dvi_pll_locked ),// output locked
    // Clock in ports
    .clk_in1 (loc_clk100m    ) // input clk_in1
  );

  //assign camera_xclk = loc_clk24m;

  camera_init
  #(
    .CAMERA_TYPE    ( "ov5640"     ),//"ov5640" or "ov7725"
    .IMAGE_TYPE     ( 0            ),// 0: RGB; 1: JPEG
    .IMAGE_WIDTH    ( DISP_WIDTH  ),// ͼƬ����
    .IMAGE_HEIGHT   ( DISP_HEIGHT ),// ͼƬ�߶�
    .IMAGE_FLIP_EN  ( 0            ),// 0: ����ת;1: ���·�ת
    .IMAGE_MIRROR_EN( 0            ) // 0: ������;1: ���Ҿ���
  )camera_init
  (
    .Clk         (loc_clk50m        ),
    .Rst_n       (~g_rst_p          ),
    .Init_Done   (camera_init_done  ),
    .camera_rst_n(                  ),
    .camera_pwdn (                  ),
    .i2c_sclk    (camera_sclk       ),
    .i2c_sdat    (camera_sdat       )
  );

  BUFG BUFG_inst (
    .O(pclk_bufg_o ), // 1-bit output: Clock output
    .I(camera_pclk )  // 1-bit input: Clock input
  );

  DVP_Capture DVP_Capture(
    .Rst_p      (g_rst_p          ),//input
    .PCLK       (pclk_bufg_o      ),//input
    .Vsync      (camera_vsync     ),//input
    .Href       (camera_href      ),//input
    .Data       (camera_data      ),//input     [7:0]

    .ImageState (                 ),//output reg
    .DataValid  (image_data_valid ),//output
    .DataPixel  (image_data       ),//output    [15:0]
    .DataHs     (image_data_hs    ),//output
    .DataVs     (image_data_vs    ),//output
    .Xaddr      (                 ),//output    [11:0]
    .Yaddr      (                 ) //output    [11:0]
  );

  assign wrfifo_wren = image_data_valid;
  assign wrfifo_din = image_data;
  assign wrfifo_clr = ~camera_init_done;
  assign rdfifo_clr = frame_begin;

  //������ʾ��
  assign disp_data = {rdfifo_dout[15:11],3'd0,rdfifo_dout[10:5],2'd0,rdfifo_dout[4:0],3'd0};
  assign rdfifo_rden = disp_data_req;

  // �Ҷ�ת��ģ�������
  assign rgb_red   = {rdfifo_dout[15:11], 3'b0};
  assign rgb_green = {rdfifo_dout[10:5],  2'b0};
  assign rgb_blue  = {rdfifo_dout[4:0],   3'b0};
  
  // ��һ����RGBת�Ҷ�
  VIP_RGB888_YCbCr444 rgb_to_gray_inst (
    .clk              (pixelclk),
    .rst_n            (reset_n),
    .vsync_in    (disp_vs),        // ʹ����ʾ��ͬ��
    .de_in     (disp_de),        // ʹ����ʾ����ʹ��
    .hsync_in       (disp_hs),        // ʹ����ʾ��ͬ��
    .per_img_red      (disp_red),
    .per_img_green    (disp_green),
    .per_img_blue     (disp_blue),
    .vsync_out   (gray_vsync),
    .de_out    (gray_href),
    .hsync_out      (gray_hs),        // ���hs�ź�
    .post_img_Y       (gray_data),
    .post_img_Cb      (),
    .post_img_Cr      ()
  );

  // �ڶ�������˹�˲������룩
  gaussian_filter  gaussian_filter_inst (
    .clk             (pixelclk),
    .rst_n           (reset_n),
    // ����ͼ�����ݣ����ԻҶ�ת��ģ�飩
    .vsync_in   (gray_vsync),
    .valid_in   (gray_href),
    .pixel_in   (gray_data),
    .hsync_in      (gray_hs),
    // �����˹�˲����ͼ��
    .hsync_out  (gaussian_hsync),
    .valid_out  (gaussian_href ),
    .vsync_out  (gaussian_vsync),
    .pixel_out  (gaussian_data)
  );

  // ��������Sobel���ߵ���(ʹ��ɫ��ͼ������)
  sobel_edge_detection sobel_inst (
    .clk         (pixelclk),
    .rst_n       (!g_rst_p),
    .hsync_in    (gray_hs),
    .vsync_in    (gray_vsync),
    .de_in       (gray_href),
    .pixel_in    (gray_data),
    .hsync_out   (sobel_hsync),
    .vsync_out   (sobel_vsync),
    .de_out      (sobel_href),
    .pixel_out   (sobel_data),
    .grad_x      (sobel_grad_x), // 输出X梯度
    .grad_y      (sobel_grad_y)  // 输出Y梯度
  );

  // Harris角点检测
  harris_corner_detector #(
    .GAUSSIAN_BLUR_EN (1)      // 启用高斯模糊平滑
  ) harris_inst (
    .clk              (pixelclk),           // 时钟
    .rst_n            (!g_rst_p),           // 复位（注意低电平有效）
    .pixel_valid      (gaussian_href),      // 像素有效信号
    .vsync_in         (gaussian_vsync),     // 场同步
    .href_in          (gaussian_href),      // 行有效
    .grad_x           (sobel_grad_x),       // X方向梯度
    .grad_y           (sobel_grad_y),       // Y方向梯度
    .corner_response  (harris_result_data), // 角点响应值
    .corner_detected  (harris_result1)      // 角点检测结果
);

  //��ʾ����
  wire [11:0] H_Addr;
  wire [11:0] V_Addr;
  
  disp_driver #(
    .AHEAD_CLK_CNT  (1)
  )disp_driver(
    .ClkDisp		(pixelclk			),
    .Rst_n		(!g_rst_p			),
    .Data		(disp_data              ),
    
    .DataReq		(disp_data_req		),
    .H_Addr		(H_Addr			),
    .V_Addr		(V_Addr			),
    .Disp_Sof		(frame_begin			),
    .Disp_HS		(disp_hs			),
    .Disp_VS		(disp_vs			),
    .Disp_Red		(disp_red			),
    .Disp_Green		(disp_green			),
    .Disp_Blue		(disp_blue			),
    .Disp_DE		(disp_de			),
    .Disp_PCLK		(disp_clk 		)
  );

  // HDMI1��ʾ�߼� - ���Ӻ���ģʽ��
  reg harris_result1_sync;
  reg [7:0] harris_result_data_sync;
  
  // 为角点放大显示保存历史数据 - 优化版本
  reg [11:0] corner_x [0:31]; // 增加角点存储容量到32个
  reg [11:0] corner_y [0:31]; // 增加角点存储容量到32个
  reg corner_valid [0:31];    // 标记哪些角点坐标有效
  reg [7:0] corner_life [0:31]; // 角点生命周期计数器
  reg [7:0] corner_strength [0:31]; // 角点强度记录
  
  // 临时变量声明
  integer i;
  reg found_slot;
  reg [7:0] min_life;
  reg [4:0] min_index;
  reg [4:0] replace_index;
  reg is_duplicate;
  // 用于角点延迟同步的中间寄存器
  reg harris_result1_sync_d1;
  reg [7:0] harris_result_data_sync_d1;
  
  // 时钟同步和角点坐标缓存
  always @(posedge pixelclk) begin
    // 添加延迟同步，解决角点与灰度图像未对齐问题
    harris_result1_sync_d1 <= harris_result1;
    harris_result_data_sync_d1 <= harris_result_data;
    harris_result1_sync <= harris_result1_sync_d1;
    harris_result_data_sync <= harris_result_data_sync_d1;
    
    // 首先更新所有角点的生命周期 - 使用指数衰减提高稳定性
    for (i = 0; i < 32; i = i + 1) begin
      if (corner_valid[i]) begin
        if (corner_life[i] > 0) begin
          // 生命周期指数衰减，新角点保持更长时间
          corner_life[i] <= (corner_life[i] * 3) >> 2; // 乘以0.75
        end else begin
          corner_valid[i] <= 1'b0; // 生命周期结束，标记为无效
        end
      end
    end
    
    // 当检测到新角点时，找到一个空闲位置或替换最旧的角点
    // 提高阈值从8'h40到8'h80，进一步减少误检测
    if (harris_result1_sync && (harris_result_data_sync > 8'h80)) begin
      found_slot = 0;
      is_duplicate = 0;
      
      // 首先检查是否为重复角点（周围已有角点）
      for (i = 0; i < 32; i = i + 1) begin
        if (!is_duplicate && corner_valid[i] && 
            (H_Addr >= corner_x[i] - 5) && (H_Addr <= corner_x[i] + 5) &&
            (V_Addr >= corner_y[i] - 5) && (V_Addr <= corner_y[i] + 5)) begin
          // 如果附近已有角点，更新其生命周期和强度
          is_duplicate = 1;
          corner_life[i] <= 8'd255;
          if (harris_result_data_sync > corner_strength[i]) begin
            corner_strength[i] <= harris_result_data_sync;
            corner_x[i] <= H_Addr;
            corner_y[i] <= V_Addr;
          end
        end
      end
      
      // 非重复角点才添加
      if (!is_duplicate) begin
        // 首先检查是否有空闲位置
        for (i = 0; i < 32; i = i + 1) begin
          if (!corner_valid[i] && !found_slot) begin
            corner_x[i] <= H_Addr;
            corner_y[i] <= V_Addr;
            corner_valid[i] <= 1'b1;
            corner_life[i] <= 8'd255; // 设置较长的生命周期
            corner_strength[i] <= harris_result_data_sync; // 记录角点强度
            found_slot = 1;
          end
        end
        
        // 如果没有空闲位置，替换生命周期最短的角点
        if (!found_slot) begin
          min_life = 8'hFF;
          min_index = 0;
          
          for (i = 0; i < 32; i = i + 1) begin
              if (corner_valid[i] && (corner_life[i] < min_life)) begin
                min_life = corner_life[i];
                min_index = i;
              end
            end
          
          // 替换找到的角点
          corner_x[min_index] <= H_Addr;
          corner_y[min_index] <= V_Addr;
          corner_valid[min_index] <= 1'b1;
          corner_life[min_index] <= 8'd255;
          corner_strength[min_index] <= harris_result_data_sync;
        end
      end
    end
  end
  
  // 判断当前像素是否在角点或其周围 - 增强版本
  function is_near_corner;
    input [11:0] current_x, current_y;
    integer i;
    reg [11:0] dist_sq;
    begin
      is_near_corner = 0;
      for (i = 0; i < 32; i = i + 1) begin
        if (corner_valid[i]) begin
          // 计算距离的平方，避免浮点数运算
          dist_sq = (current_x - corner_x[i]) * (current_x - corner_x[i]) + 
                   (current_y - corner_y[i]) * (current_y - corner_y[i]);
          // 距离阈值为4像素（平方为16），可以根据需要调整
          if (dist_sq <= 16) begin
            is_near_corner = 1;
          end
        end
      end
    end
  endfunction
  
  // 四分屏计算参数
  wire [11:0] half_width = DISP_WIDTH / 2;
  wire [11:0] half_height = DISP_HEIGHT / 2;
  wire is_top_left = (H_Addr < half_width) && (V_Addr < half_height);
  wire is_top_right = (H_Addr >= half_width) && (V_Addr < half_height);
  wire is_bottom_left = (H_Addr < half_width) && (V_Addr >= half_height);
  wire is_bottom_right = (H_Addr >= half_width) && (V_Addr >= half_height);
  
  // ��ʾģʽѡ�� - ���ݴ���ʱ��ȡ��
  always @(posedge pixelclk) begin
    case (display_mode)
      4'b0000: begin // ���˻���
        hdmi1_red <= gray_data;
        hdmi1_green <= gray_data;
        hdmi1_blue <= gray_data;
      end
      4'b0001: begin // ��˹�˲��
        hdmi1_red <= gaussian_data;
        hdmi1_green <= gaussian_data;
        hdmi1_blue <= gaussian_data;
      end
      4'b0010: begin // Sobel���ߵ���
        hdmi1_red <= sobel_data;
        hdmi1_green <= sobel_data;
        hdmi1_blue <= sobel_data;
      end
      4'b0011: begin // Harris角点检测 - 优化角点显示
        // 扩大角点显示为3x3像素
        if ((harris_result1_sync && (harris_result_data_sync > 8'h80)) || 
            is_near_corner(H_Addr, V_Addr)) begin
            // 角点用红色标记
            hdmi1_red <= 8'hFF;
            hdmi1_green <= 8'h00;
            hdmi1_blue <= 8'h00;
        end else begin
          // 背景保持原始灰度图像
          hdmi1_red <= gray_data;
          hdmi1_green <= gray_data;
          hdmi1_blue <= gray_data;
        end
      end
      4'b0100: begin // Sobel上显示角点
        // 扩大角点显示为3x3像素
        if ((harris_result1_sync && (harris_result_data_sync > 8'h80)) || 
            is_near_corner(H_Addr, V_Addr)) begin
          // 角点用红色标记
          hdmi1_red <= 8'hFF;
          hdmi1_green <= 8'h00;
          hdmi1_blue <= 8'h00; // 角点用红色标记
        end else begin
          // 背景显示Sobel边缘检测结果
          hdmi1_red <= sobel_data;
          hdmi1_green <= sobel_data;
          hdmi1_blue <= sobel_data;
        end
      end
      4'b0101: begin // 二分屏1：灰度 + 高斯滤波
        if (H_Addr < half_width) begin
          // 左半边：灰度图像
          hdmi1_red <= gray_data;
          hdmi1_green <= gray_data;
          hdmi1_blue <= gray_data;
        end else begin
          // 右半边：高斯滤波
          hdmi1_red <= gaussian_data;
          hdmi1_green <= gaussian_data;
          hdmi1_blue <= gaussian_data;
        end
      end
      4'b0110: begin // 二分屏2：Sobel边缘检测 + Harris角点检测
        if (H_Addr < half_width) begin
          // 左半边：Sobel边缘检测
          hdmi1_red <= sobel_data;
          hdmi1_green <= sobel_data;
          hdmi1_blue <= sobel_data;
        end else begin
          // 右半边：Harris角点检测
          // 扩大角点显示为3x3像素
          if ((harris_result1_sync && (harris_result_data_sync > 8'h80)) || 
              is_near_corner(H_Addr, V_Addr)) begin
            // 角点用红色标记
            hdmi1_red <= 8'hFF;
            hdmi1_green <= 8'h00;
            hdmi1_blue <= 8'h00; // 角点用红色标记
          end else begin
            hdmi1_red <= gray_data;
            hdmi1_green <= gray_data;
            hdmi1_blue <= gray_data;
          end
        end
      end
      4'b0111: begin // 二分屏3：Sobel角点显示（左） + Harris角点检测（右）
        if (H_Addr < half_width) begin
          // 左半边：Sobel上显示角点
          if ((harris_result1_sync && (harris_result_data_sync > 8'h80)) || 
              is_near_corner(H_Addr, V_Addr)) begin
            // 角点用红色标记
            hdmi1_red <= 8'hFF;
            hdmi1_green <= 8'h00;
            hdmi1_blue <= 8'h00; // 角点用红色标记
          end else begin
            // 背景显示Sobel边缘检测结果
            hdmi1_red <= sobel_data;
            hdmi1_green <= sobel_data;
            hdmi1_blue <= sobel_data;
          end
        end else begin
          // 右半边：Harris角点检测
          // 扩大角点显示为3x3像素
          if ((harris_result1_sync && (harris_result_data_sync > 8'h80)) || 
              is_near_corner(H_Addr, V_Addr)) begin
            // 角点用红色标记
            hdmi1_red <= 8'hFF;
            hdmi1_green <= 8'h00;
            hdmi1_blue <= 8'h00; // 角点用红色标记
          end else begin
            hdmi1_red <= gray_data;
            hdmi1_green <= gray_data;
            hdmi1_blue <= gray_data;
          end
        end
      end
      4'b1000: begin // 四分屏模式
        if (is_top_left) begin
          // 左上：灰度图像
          hdmi1_red <= gray_data;
          hdmi1_green <= gray_data;
          hdmi1_blue <= gray_data;
        end else if (is_top_right) begin
          // 右上：高斯滤波
          hdmi1_red <= gaussian_data;
          hdmi1_green <= gaussian_data;
          hdmi1_blue <= gaussian_data;
        end else if (is_bottom_left) begin
          // 左下：Sobel边缘检测
          hdmi1_red <= sobel_data;
          hdmi1_green <= sobel_data;
          hdmi1_blue <= sobel_data;
        end else if (is_bottom_right) begin
          // 右下：Harris角点检测
          // 扩大角点显示为3x3像素
          if ((harris_result1_sync && (harris_result_data_sync > 8'h80)) || 
              is_near_corner(H_Addr, V_Addr)) begin
            // 角点用红色标记
            hdmi1_red <= 8'hFF;
            hdmi1_green <= 8'h00;
            hdmi1_blue <= 8'h00; // 角点用红色标记
          end else begin
            hdmi1_red <= gray_data;
            hdmi1_green <= gray_data;
            hdmi1_blue <= gray_data;
          end
        end else begin
          // 默认显示黑色
          hdmi1_red <= 8'h00;
          hdmi1_green <= 8'h00;
          hdmi1_blue <= 8'h00;
        end
      end
      4'b1001: begin // 四分屏2模式（右上角改为Sobel角点显示）
        if (is_top_left) begin
          // 左上：灰度图像
          hdmi1_red <= gray_data;
          hdmi1_green <= gray_data;
          hdmi1_blue <= gray_data;
        end else if (is_top_right) begin
          // 右上：Sobel角点显示
          if ((harris_result1_sync && (harris_result_data_sync > 8'h80)) || 
              is_near_corner(H_Addr, V_Addr)) begin
            // 角点用红色标记
            hdmi1_red <= 8'hFF;
            hdmi1_green <= 8'h00;
            hdmi1_blue <= 8'h00; // 角点用红色标记
          end else begin
            // 背景显示Sobel边缘检测结果
            hdmi1_red <= sobel_data;
            hdmi1_green <= sobel_data;
            hdmi1_blue <= sobel_data;
          end
        end else if (is_bottom_left) begin
          // 左下：Sobel边缘检测
          hdmi1_red <= sobel_data;
          hdmi1_green <= sobel_data;
          hdmi1_blue <= sobel_data;
        end else if (is_bottom_right) begin
          // 右下：Harris角点检测
          // 扩大角点显示为3x3像素
          if ((harris_result1_sync && (harris_result_data_sync > 8'h80)) || 
              is_near_corner(H_Addr, V_Addr)) begin
            // 角点用红色标记
            hdmi1_red <= 8'hFF;
            hdmi1_green <= 8'h00;
            hdmi1_blue <= 8'h00; // 角点用红色标记
          end else begin
            hdmi1_red <= gray_data;
            hdmi1_green <= gray_data;
            hdmi1_blue <= gray_data;
          end
        end else begin
          // 默认显示黑色
          hdmi1_red <= 8'h00;
          hdmi1_green <= 8'h00;
          hdmi1_blue <= 8'h00;
        end
      end
      default: begin // 默认灰度显示
        hdmi1_red <= gray_data;
        hdmi1_green <= gray_data;
        hdmi1_blue <= gray_data;
      end
    endcase
  end

  //HDMI1 - ��ʾHarris�ǵ�����
  dvi_encoder dvi_encoder1(
    .pixelclk    (pixelclk),
    .pixelclk5x  (pixelclk5x),
    .rst_p       (g_rst_p),
    .blue_din    (hdmi1_blue),
    .green_din   (hdmi1_green),
    .red_din     (hdmi1_red),
    .hsync       (disp_hs),
    .vsync       (disp_vs),
    .de          (disp_de),
    .tmds_clk_p  (hdmi1_clk_p),
    .tmds_clk_n  (hdmi1_clk_n),
    .tmds_data_p (hdmi1_dat_p),
    .tmds_data_n (hdmi1_dat_n)
  );

  assign hdmi1_oe = 1'b1;
  
  //HDMI2 - �ر����
  dvi_encoder dvi_encoder2(
    .pixelclk    (pixelclk),
    .pixelclk5x  (pixelclk5x),
    .rst_p       (g_rst_p),
    .blue_din    (8'h00),    // �ر����
    .green_din   (8'h00),
    .red_din     (8'h00),
    .hsync       (disp_hs),
    .vsync       (disp_vs),
    .de          (disp_de),
    .tmds_clk_p  (hdmi2_clk_p),
    .tmds_clk_n  (hdmi2_clk_n),
    .tmds_data_p (hdmi2_dat_p),
    .tmds_data_n (hdmi2_dat_n)
  );

  assign hdmi2_oe = 1'b0;  // ����HDMI2���

  ddr3_ctrl_2port #(
    .WR_BYTE_ADDR_BEGIN (0   ),
    .WR_BYTE_ADDR_END   (DISP_WIDTH*DISP_HEIGHT*2),
    .RD_BYTE_ADDR_BEGIN (0   ),
    .RD_BYTE_ADDR_END   (DISP_WIDTH*DISP_HEIGHT*2),
    .FIFO_ADDR_DEPTH   (64)
  )
  ddr3_ctrl_2port(
    //clock reset
    .ddr3_clk200m  (loc_clk200m   ),
    .ddr3_rst_n    (ddr3_rst_n    ),
    .ddr3_init_done(ddr3_init_done),
    //wr_fifo Interface
    .wrfifo_clr    (wrfifo_clr    ),
    .wrfifo_clk    (pclk_bufg_o   ),
    .wrfifo_wren   (wrfifo_wren   ),
    .wrfifo_din    (wrfifo_din    ),
    .wrfifo_full   (              ),
    .wrfifo_wr_cnt (              ),
    //rd_fifo Interface
    .rdfifo_clr    (rdfifo_clr    ),
    .rdfifo_clk    (pixelclk      ),
    .rdfifo_rden   (rdfifo_rden   ),
    .rdfifo_dout   (rdfifo_dout   ),
    .rdfifo_empty  (              ),
    .rdfifo_rd_cnt (              ),
    //DDR3 Interface
    // Inouts
    .ddr3_dq       (ddr3_dq       ),
    .ddr3_dqs_n    (ddr3_dqs_n    ),
    .ddr3_dqs_p    (ddr3_dqs_p    ),
    // Outputs      
    .ddr3_addr     (ddr3_addr     ),
    .ddr3_ba       (ddr3_ba       ),
    .ddr3_ras_n    (ddr3_ras_n    ),
    .ddr3_cas_n    (ddr3_cas_n    ),
    .ddr3_we_n     (ddr3_we_n     ),
    .ddr3_reset_n  (ddr3_reset_n  ),
    .ddr3_ck_p     (ddr3_ck_p     ),
    .ddr3_ck_n     (ddr3_ck_n     ),
    .ddr3_cke      (ddr3_cke      ),
    .ddr3_cs_n     (ddr3_cs_n     ),
    .ddr3_dm       (ddr3_dm       ),
    .ddr3_odt      (ddr3_odt      )
  );

endmodule