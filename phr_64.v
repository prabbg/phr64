// PHR-64 FPGA graphing calculator
// Top-level entity: phr_64
// All modules are included in this file.

`timescale 1ns/1ps

`define OP_CONST 4'h0
`define OP_X     4'h1
`define OP_ADD   4'h2
`define OP_SUB   4'h3
`define OP_MUL   4'h4
`define OP_DIV   4'h5
`define OP_NEG   4'h6
`define OP_POW   4'h7
`define OP_END   4'hF


module phr_64 (
    CLOCK_50,
    SW,
    KEY,
    VGA_R,
    VGA_G,
    VGA_B,
    VGA_CLK,
    VGA_SYNC_N,
    VGA_BLANK_N,
    VGA_HS,
    VGA_VS,
    LEDR
);

input wire CLOCK_50; // 50 MHz board clock
input wire [9:0] SW; // Mode, grid and reset switches
input wire [3:0] KEY; // Four active-low buttons
output wire [7:0] VGA_R; // Red VGA channel
output wire [7:0] VGA_G; // Green VGA channel
output wire [7:0] VGA_B; // Blue VGA channel
output wire VGA_CLK; // VGA pixel clock
output wire VGA_SYNC_N; // VGA sync control
output wire VGA_BLANK_N; // High during visible pixels
output wire VGA_HS; // Horizontal sync
output wire VGA_VS; // Vertical sync
output wire [9:0] LEDR; // Status LEDs

 
    localparam [1:0] FOCUS_EDITOR   = 2'd0,
                     FOCUS_STACK    = 2'd1,
                     FOCUS_FUNCTION = 2'd2,
                     FOCUS_GRAPH    = 2'd3;
 
    localparam [5:0] STACK_VISIBLE_ROWS = 6'd3;
    localparam [7:0] FUNCTION_VISIBLE_ROWS = 8'd10;
 
    wire reset = SW[9];
 
    // Synchronize dark mode, boxes/grid, and the three view switches.
    reg [4:0] sw_meta, sw_sync;
 
    always @(posedge CLOCK_50 or posedge reset) begin
        if (reset) begin
            sw_meta <= 5'd0;
            sw_sync <= 5'd0;
        end else begin
            sw_meta <= {SW[8], SW[3:0]};
            sw_sync <= sw_meta;
        end
    end
 
    wire dark_mode = sw_sync[4];
    wire grid_enable = sw_sync[3]; // Graph grid only; menu panels stay visible
 
    // Mode priority: graph, function memory, stack, then editor.
    wire [1:0] active_mode = sw_sync[0] ? FOCUS_GRAPH :
                             sw_sync[2] ? FOCUS_FUNCTION :
                             sw_sync[1] ? FOCUS_STACK : FOCUS_EDITOR;
    wire graph_view = (active_mode == FOCUS_GRAPH);
 
    wire pixel_clk;
    wire [3:0] press;
 
    pixel_clock_divider divider (
        .clk_50(CLOCK_50),
        .reset(reset),
        .clk_25(pixel_clk)
    );
 
    assign VGA_CLK = pixel_clk;
 
    button_debouncer buttons (
        .clk(CLOCK_50),
        .reset(reset),
        .key_n(KEY),
        .press(press)
    );
 
    wire [6:0] builder_instruction_addr, display_instruction_addr;
    wire [27:0] builder_instruction_word, display_instruction_word;
    wire program_ready;
    wire [7:0] program_length;
    wire [3:0] selected;
    wire entering_operand;
    wire signed [11:0] number;
    wire [3:0] exponent;
    wire builder_ready, builder_busy, builder_error;
    wire graph_busy, graph_ready, graph_done;
 
    // Each committed append or delete changes the program length.
    // Reset the previous build, then start replay on the following cycle.
    reg [7:0] build_length;
    reg rebuild_reset, rebuild_start;
    wire program_changed = (program_length != build_length);
    wire build_invalid = program_changed || rebuild_reset;
    wire builder_reset = reset || rebuild_reset;
 
    always @(posedge CLOCK_50 or posedge reset) begin
        if (reset) begin
            build_length <= 8'd0;
            rebuild_reset <= 1'b0;
            rebuild_start <= 1'b0;
        end else begin
            build_length <= program_length;
            rebuild_reset <= program_changed;
            rebuild_start <= rebuild_reset && (build_length != 8'd0);
        end
    end
 
    // Cover the handoff between builder completion and graph sampling.
    wire waiting_for_graph = builder_ready && program_ready && !graph_ready;
    wire editor_lock = build_invalid || rebuild_start || builder_busy ||
                       graph_busy || waiting_for_graph;
 
    program_editor editor (
        .clk(CLOCK_50),
        .reset(reset),
        .press((active_mode == FOCUS_EDITOR) ? press : 4'd0),
        .evaluator_busy(editor_lock),
        .program_addr(builder_instruction_addr),
        .program_word(builder_instruction_word),
        .program_ready(program_ready),
        .program_length(program_length),
        .selected(selected),
        .entering_operand(entering_operand),
        .number(number),
        .exponent(exponent),
        .display_addr(display_instruction_addr),
        .display_word(display_instruction_word)
    );
 
    wire function_we;
    wire [6:0] function_waddr, root_addr, function_raddr;
    wire [27:0] function_wdata, function_rdata;
    wire [7:0] node_count;
    wire [5:0] stack_depth;
    wire [6:0] stack_display_addr, stack_display_node, function_display_addr;
    wire [27:0] function_display_word;
 
    wire stack_valid = !build_invalid &&
                       ({1'b0, stack_display_addr} < {2'b0, stack_depth});
    wire function_valid = !build_invalid &&
                          ({1'b0, function_display_addr} < node_count);
 
    expression_tree_builder builder (
        .clk(CLOCK_50),
        .reset(builder_reset),
        .start(rebuild_start),
        .instruction_addr(builder_instruction_addr),
        .instruction(builder_instruction_word),
        .program_length(build_length),
        .busy(builder_busy),
        .stack_read_addr(stack_display_addr),
        .stack_read_node(stack_display_node),
        .function_we(function_we),
        .function_waddr(function_waddr),
        .function_wdata(function_wdata),
        .root_addr(root_addr),
        .node_count(node_count),
        .ready(builder_ready),
        .error(builder_error),
        .stack_depth(stack_depth),
        .reciprocal_match(is_one_over_x)
    );
 
    node_memory function_memory (
        .clk(CLOCK_50),
        .write_enable(function_we),
        .write_addr(function_waddr),
        .write_node(function_wdata),
        .read_addr(function_raddr),
        .read_node(function_rdata),
        .display_addr(function_display_addr),
        .display_node(function_display_word)
    );
 
    // The builder recognizes this tree without extra Function Memory read ports.
    wire is_one_over_x;
 
    wire eval_start, eval_busy, eval_done, eval_error;
    wire signed [23:0] eval_x, eval_y;
 
    expression_evaluator evaluator (
        .clk(CLOCK_50),
        .reset(builder_reset),
        .start(eval_start),
        .x_in(eval_x),
        .root_addr(root_addr),
        .node_count(node_count),
        .function_raddr(function_raddr),
        .function_rdata(function_rdata),
        .busy(eval_busy),
        .done(eval_done),
        .error(eval_error),
        .y_out(eval_y)
    );
 
    // Launch the sampler once when the builder first reports a valid root.
    reg builder_ready_d;
 
    always @(posedge CLOCK_50 or posedge builder_reset) begin
        if (builder_reset)
            builder_ready_d <= 1'b0;
        else
            builder_ready_d <= builder_ready;
    end
 
    wire graph_start = builder_ready && !builder_ready_d;
    wire [9:0] px, py;
    wire [18:0] vertical_entry;
    wire [10:0] horizontal_entry;
 
    graph_sampler sampler (
        .clk(CLOCK_50),
        .reset(builder_reset),
        .start(graph_start),
        .reciprocal_mode(is_one_over_x),
        .eval_start(eval_start),
        .eval_x(eval_x),
        .eval_done(eval_done),
        .eval_error(eval_error),
        .eval_y(eval_y),
        .read_column(px),
        .read_row(py),
        .vertical_entry(vertical_entry),
        .horizontal_entry(horizontal_entry),
        .busy(graph_busy),
        .ready(graph_ready),
        .done(graph_done)
    );
 
    // Stack scrolls from the top. Function memory scrolls by ascending address.
    reg [6:0] stack_offset, function_base;
 
    wire [6:0] stack_max = (stack_depth > STACK_VISIBLE_ROWS) ?
                           (stack_depth - STACK_VISIBLE_ROWS) : 7'd0;
    wire [6:0] function_max = (node_count > FUNCTION_VISIBLE_ROWS) ?
                              (node_count - FUNCTION_VISIBLE_ROWS) : 7'd0;
 
    always @(posedge CLOCK_50 or posedge reset) begin
        if (reset) begin
            stack_offset <= 7'd0;
            function_base <= 7'd0;
        end else if (program_changed) begin
            stack_offset <= 7'd0;
            function_base <= 7'd0;
        end else begin
            if (stack_offset > stack_max)
                stack_offset <= stack_max;
            else if (active_mode == FOCUS_STACK) begin
                if (press[0] && stack_offset != 7'd0)
                    stack_offset <= stack_offset - 7'd1;
                else if (press[1] && stack_offset < stack_max)
                    stack_offset <= stack_offset + 7'd1;
            end
 
            if (function_base > function_max)
                function_base <= function_max;
            else if (active_mode == FOCUS_FUNCTION) begin
                if (press[0] && function_base != 7'd0)
                    function_base <= function_base - 7'd1;
                else if (press[1] && function_base < function_max)
                    function_base <= function_base + 7'd1;
            end
        end
    end
 
    wire [6:0] stack_base = (stack_offset <= stack_max) ?
                            (stack_max - stack_offset) : 7'd0;
    wire [7:0] menu_shade;
    wire [23:0] menu_color = {menu_shade, menu_shade, menu_shade};
 
    menu_renderer menu (
        .clk(CLOCK_50),
        .px(px),
        .py(py),
        .selected(selected),
        .dark_mode(dark_mode),
            .focus(active_mode),
        .editing_operand(entering_operand),
        .build_error(builder_error),
        .number(number),
        .exponent(exponent),
        .program_count(program_length),
        .program_addr(display_instruction_addr),
        .program_word(display_instruction_word),
        .stack_base(stack_base),
        .function_base(function_base),
        .stack_count({2'b0, stack_depth}),
        .stack_addr(stack_display_addr),
        .stack_valid(stack_valid),
        .stack_node(stack_display_node),
        .function_addr(function_display_addr),
        .function_valid(function_valid),
        .function_word(function_display_word),
        .shade(menu_shade)
    );
 
    wire visible = (px < 10'd640) && (py < 10'd480);
    wire graph_enable = graph_ready && builder_ready && program_ready &&
                        !build_invalid;
    wire [23:0] graph_color;
 
    graph_pixel_renderer graph_renderer (
        .px(px),
        .py(py),
        .visible(visible),
        .vertical_entry(vertical_entry),
        .horizontal_entry(horizontal_entry),
        .grid_enable(grid_enable),
        .graph_enable(graph_enable),
        .color(graph_color)
    );
 
    wire [23:0] themed_graph_color = dark_mode ? graph_color : ~graph_color;
    wire [23:0] color = graph_view ? themed_graph_color : menu_color;
 
    vga_timing video (
        .pixel_clk(pixel_clk),
        .reset(reset),
        .color(color),
        .px(px),
        .py(py),
        .VGA_SYNC_N(VGA_SYNC_N),
        .VGA_BLANK_N(VGA_BLANK_N),
        .VGA_HS(VGA_HS),
        .VGA_VS(VGA_VS),
        .VGA_R(VGA_R),
        .VGA_G(VGA_G),
        .VGA_B(VGA_B)
    );
 
    assign LEDR = {1'b0, graph_ready, graph_done, graph_busy,
                   eval_busy, builder_error, builder_ready,
                   program_ready, (stack_depth == 6'd1), graph_view};
 
endmodule

module pixel_clock_divider (
    clk_50,
    reset,
    clk_25
);

input wire clk_50; // Board clock
input wire reset; // Reset clock divider
output reg clk_25; // 25 MHz VGA clock

always @(posedge clk_50 or posedge reset) begin
    if (reset)
        clk_25 <= 1'b0;
    else
        clk_25 <= ~clk_25;
end

endmodule

module button_debouncer (
    clk,
    reset,
    key_n,
    press
);

input wire clk; // Main clock
input wire reset; // Resets the button debouncer
input wire [3:0] key_n; // Active-low button inputs
output wire [3:0] press; // One-clock button press pulses
 
    // At 50 MHz, 500,000 consecutive samples span 10 ms.
    localparam [18:0] DEBOUNCE_LAST_COUNT = 19'd499999;
 
    reg [3:0] key_meta_n, key_sync_n;
    reg [3:0] stable_n, previous_stable_n;
    reg [18:0] counter [0:3];
    integer i;
 
    always @(posedge clk or posedge reset) begin
        if (reset) begin
            key_meta_n <= 4'hF;
            key_sync_n <= 4'hF;
            stable_n <= 4'hF;
            previous_stable_n <= 4'hF;
 
            for (i = 0; i < 4; i = i + 1)
                counter[i] <= 19'd0;
        end else begin
            key_meta_n <= key_n;
            key_sync_n <= key_meta_n;
            previous_stable_n <= stable_n;
 
            for (i = 0; i < 4; i = i + 1) begin
                if (key_sync_n[i] == stable_n[i]) begin
                    counter[i] <= 19'd0;
                end else if (counter[i] == DEBOUNCE_LAST_COUNT) begin
                    stable_n[i] <= key_sync_n[i];
                    counter[i] <= 19'd0;
                end else begin
                    counter[i] <= counter[i] + 19'd1;
                end
            end
        end
    end
 
    // Pulse for one clock when a debounced key goes from released (1) to pressed (0).
    assign press = previous_stable_n & ~stable_n;
 
endmodule

module program_editor (
    clk,
    reset,
    press,
    evaluator_busy,
    program_addr,
    program_word,
    program_ready,
    program_length,
    selected,
    entering_operand,
    number,
    exponent,
    display_addr,
    display_word
);
 
    // Inputs
    input wire clk; // Clock for the editor and memory reads
    input wire reset; // Resets the editor
    input wire [3:0] press; // Buttons: up, down, OK, delete
    input wire evaluator_busy; // Stops edits while the evaluator is busy
    input wire [6:0] program_addr; // Address requested by the Function Builder
    input wire [6:0] display_addr; // Address requested by the menu
 
    // Outputs
    output reg [27:0] program_word; // Instruction returned to the Function Builder
    output reg program_ready; // Set when END is inserted
    output reg [7:0] program_length; // Current instruction count
    output reg [3:0] selected; // Selected instruction in the menu
    output reg entering_operand; // We're entering a value for PSH or POW
    output reg signed [11:0] number; // Integer for PSH, from -2048 to 2047
    output reg [3:0] exponent; // Exponent for POW, from 0 to 15
    output reg [27:0] display_word; // Instruction returned to the display
 
    // 64 instructions, 28 bits each. The final slot is reserved for END.
    reg [27:0] instruction_mem [0:63];
 
    // Menu item 8 represents END; items 0 through 7 use their opcodes.
    wire [3:0] selected_opcode =
        (selected == 4'd8) ? `OP_END : selected;
 
    wire can_append = !program_ready &&
        ((program_length < 8'd63) ||
         ((program_length == 8'd63) && (selected_opcode == `OP_END)));
 
    // Both read ports are synchronous. Invalid addresses return a blank
    // instruction for the display or END for the Function Builder.
    // The external address ports remain 7 bits until integration.
    always @(posedge clk) begin
        if (reset) begin
            program_word <= {`OP_END, 24'd0};
            display_word <= 28'd0;
        end else begin
            if (!program_addr[6] &&
                ({1'b0, program_addr} < program_length)) begin
                program_word <= instruction_mem[program_addr[5:0]];
            end else begin
                program_word <= {`OP_END, 24'd0};
            end
 
            if (!display_addr[6] &&
                ({1'b0, display_addr} < program_length)) begin
                display_word <= instruction_mem[display_addr[5:0]];
            end else begin
                display_word <= 28'd0;
            end
        end
    end
 
    // Edit the instruction sequence from the four button press signals.
    always @(posedge clk) begin
        if (reset) begin
            selected         <= 4'd0;
            entering_operand <= 1'b0;
            number           <= 12'sd0;
            exponent         <= 4'd0;
            program_length   <= 8'd0;
            program_ready    <= 1'b0;
        end else if (!evaluator_busy) begin
            if (entering_operand) begin
                if (press[3]) begin
                    entering_operand <= 1'b0;
 
                end else if (press[2]) begin
                    if (selected_opcode == `OP_CONST) begin
                        instruction_mem[program_length[5:0]] <=
                            {`OP_CONST, number, 12'b0};
                    end else begin
                        instruction_mem[program_length[5:0]] <=
                            {`OP_POW, 20'b0, exponent};
                    end
 
                    program_length   <= program_length + 8'd1;
                    entering_operand <= 1'b0;
 
                end else if (press[0]) begin
                    if ((selected_opcode == `OP_CONST) &&
                        (number < 12'sh7FF)) begin
                        number <= number + 12'sd1;
                    end
 
                    if ((selected_opcode == `OP_POW) &&
                        (exponent < 4'd15)) begin
                        exponent <= exponent + 4'd1;
                    end
 
                end else if (press[1]) begin
                    if ((selected_opcode == `OP_CONST) &&
                        (number > 12'sh800)) begin
                        number <= number - 12'sd1;
                    end
 
                    if ((selected_opcode == `OP_POW) &&
                        (exponent > 4'd0)) begin
                        exponent <= exponent - 4'd1;
                    end
                end
 
            end else if (press[3]) begin
                if (program_length != 8'd0) begin
                    program_length <= program_length - 8'd1;
                    program_ready  <= 1'b0;
                end
 
            end else if (press[2]) begin
                if (can_append) begin
                    if ((selected_opcode == `OP_CONST) ||
                        (selected_opcode == `OP_POW)) begin
                        entering_operand <= 1'b1;
                        number           <= 12'sd0;
                        exponent         <= 4'd0;
                    end else begin
                        instruction_mem[program_length[5:0]] <=
                            {selected_opcode, 24'b0};
 
                        program_length <= program_length + 8'd1;
                        program_ready  <= (selected_opcode == `OP_END);
                    end
                end
 
            end else if (press[0]) begin
                selected <= (selected == 4'd0) ? 4'd8 : selected - 4'd1;
 
            end else if (press[1]) begin
                selected <= (selected == 4'd8) ? 4'd0 : selected + 4'd1;
            end
        end
    end
 
endmodule

module vga_timing (
    pixel_clk,
    reset,
    color,
    px,
    py,
    VGA_SYNC_N,
    VGA_BLANK_N,
    VGA_HS,
    VGA_VS,
    VGA_R,
    VGA_G,
    VGA_B
);

input wire pixel_clk; // VGA pixel clock
input wire reset; // Resets the display timing
input wire [23:0] color; // RGB color requested for the current pixel
output reg [9:0] px; // Current horizontal pixel
output reg [9:0] py; // Current vertical pixel
output wire VGA_SYNC_N; // VGA synchronization control
output reg VGA_BLANK_N; // Visible-area signal
output reg VGA_HS; // Horizontal sync pulse
output reg VGA_VS; // Vertical sync pulse
output reg [7:0] VGA_R; // Red channel
output reg [7:0] VGA_G; // Green channel
output reg [7:0] VGA_B; // Blue channel
 
    // Horizontal timing in pixels. The sync end is exclusive.
    localparam [9:0] H_VISIBLE    = 10'd640,
                     H_SYNC_START = 10'd656,
                     H_SYNC_END   = 10'd752,
                     H_LAST_PIXEL = 10'd799;
 
    // Vertical timing in lines. The sync end is exclusive.
    localparam [9:0] V_VISIBLE    = 10'd480,
                     V_SYNC_START = 10'd490,
                     V_SYNC_END   = 10'd492,
                     V_LAST_LINE  = 10'd524;
 
    wire visible      = (px < H_VISIBLE) && (py < V_VISIBLE);
    wire hsync_active = (px >= H_SYNC_START) && (px < H_SYNC_END);
    wire vsync_active = (py >= V_SYNC_START) && (py < V_SYNC_END);
 
    assign VGA_SYNC_N = 1'b0;
 
    // Reset the scan position even while the pixel clock is stopped.
    always @(posedge pixel_clk or posedge reset) begin
        if (reset) begin
            px <= 10'd0;
            py <= 10'd0;
        end else if (px == H_LAST_PIXEL) begin
            px <= 10'd0;
            py <= (py == V_LAST_LINE) ? 10'd0 : py + 10'd1;
        end else begin
            px <= px + 10'd1;
        end
    end
 
    // Register color, blanking, and sync together for the current pixel.
    always @(posedge pixel_clk or posedge reset) begin
        if (reset) begin
            VGA_HS <= 1'b1;
            VGA_VS <= 1'b1;
            VGA_BLANK_N <= 1'b0;
            {VGA_R, VGA_G, VGA_B} <= 24'h000000;
        end else begin
            VGA_HS <= !hsync_active;
            VGA_VS <= !vsync_active;
            VGA_BLANK_N <= visible;
            {VGA_R, VGA_G, VGA_B} <= visible ? color : 24'h000000;
        end
    end
 
endmodule

module menu_renderer (
    clk,
    px,
    py,
    selected,
    dark_mode,
    focus,
    editing_operand,
    build_error,
    number,
    exponent,
    program_count,
    program_addr,
    program_word,
    stack_base,
    function_base,
    stack_count,
    stack_addr,
    stack_valid,
    stack_node,
    function_addr,
    function_valid,
    function_word,
    shade
);

input wire clk; // Main clock for preformatting display values
input wire [9:0] px; // Horizontal pixel position
input wire [9:0] py; // Vertical pixel position
input wire [3:0] selected; // Current instruction menu selection
input wire dark_mode; // Switches between light and dark colors
input wire [1:0] focus; // Selects the active menu section
input wire editing_operand; // Currently entering a PSH or POW value
input wire build_error; // Indicates a problem building the expression
input wire signed [11:0] number; // Number being entered for PSH
input wire [3:0] exponent; // Exponent being entered for POW

input wire [7:0] program_count; // Number of instructions in Program Memory
output wire [6:0] program_addr; // Program Memory address to display
input wire [27:0] program_word; // Instruction read for the display

input wire [6:0] stack_base; // First visible stack address
input wire [6:0] function_base; // First Function Memory address on screen
input wire [7:0] stack_count; // Number of valid stack entries
output wire [6:0] stack_addr; // Stack entry to display
input wire stack_valid; // Indicates a valid stack entry
input wire [6:0] stack_node; // Node address stored in that entry
output wire [6:0] function_addr; // Function Memory address to display
input wire function_valid; // Indicates a valid function node
input wire [27:0] function_word; // Node data returned by Function Memory
output reg [7:0] shade; // Grayscale value for the current pixel

wire [8:0] x = px[9:1];
wire [8:0] y = py[9:1];
wire [8:0] select_y = 9'd46 + selected * 9'd15;

// Address generation follows the line currently being scanned.
// Program Memory has 64 entries, but its external port remains 7 bits.
wire [7:0] program_base = (program_count > 8'd11) ?
    program_count - 8'd11 : 8'd0;

reg [3:0] program_slot;
reg [8:0] program_row_y;

always @* begin
    program_slot = 4'd0;
    program_row_y = 9'd49;
    if (y >= 9'd179) begin
        program_slot = 4'd10;
        program_row_y = 9'd179;
    end else if (y >= 9'd166) begin
        program_slot = 4'd9;
        program_row_y = 9'd166;
    end else if (y >= 9'd153) begin
        program_slot = 4'd8;
        program_row_y = 9'd153;
    end else if (y >= 9'd140) begin
        program_slot = 4'd7;
        program_row_y = 9'd140;
    end else if (y >= 9'd127) begin
        program_slot = 4'd6;
        program_row_y = 9'd127;
    end else if (y >= 9'd114) begin
        program_slot = 4'd5;
        program_row_y = 9'd114;
    end else if (y >= 9'd101) begin
        program_slot = 4'd4;
        program_row_y = 9'd101;
    end else if (y >= 9'd88) begin
        program_slot = 4'd3;
        program_row_y = 9'd88;
    end else if (y >= 9'd75) begin
        program_slot = 4'd2;
        program_row_y = 9'd75;
    end else if (y >= 9'd62) begin
        program_slot = 4'd1;
        program_row_y = 9'd62;
    end
end

wire [8:0] program_glyph_y = y - program_row_y;
wire [7:0] program_row = program_base + {4'd0, program_slot};
assign program_addr = (program_row < 8'd64) ?
    {1'b0, program_row[5:0]} : 7'd0;

// Three stack rows, ten logical pixels apart.
reg [1:0] stack_slot;
reg [3:0] stack_glyph_y;

always @* begin
    stack_slot = 2'd0;
    stack_glyph_y = 4'd0;
    if (y >= 9'd46 && y < 9'd56) begin
        stack_glyph_y = y - 9'd46;
    end else if (y >= 9'd56 && y < 9'd66) begin
        stack_slot = 2'd1;
        stack_glyph_y = y - 9'd56;
    end else if (y >= 9'd66 && y < 9'd76) begin
        stack_slot = 2'd2;
        stack_glyph_y = y - 9'd66;
    end
end

wire [7:0] stack_top = (stack_count >= 8'd3) ?
    {1'b0, stack_base} + 8'd2 : stack_count - 8'd1;
wire [7:0] stack_row = (y >= 9'd46 && y < 9'd76) ?
    stack_top - {6'd0, stack_slot} : 8'd255;
assign stack_addr = (stack_row < 8'd128) ? stack_row[6:0] : 7'd0;

// Ten Function Memory rows, each nine logical pixels tall.
reg [3:0] function_slot;
reg [3:0] function_glyph_y;

always @* begin
    function_slot = 4'd0;
    function_glyph_y = 4'd0;
    if (y >= 9'd194 && y < 9'd203) begin
        function_slot = 4'd9;
        function_glyph_y = y - 9'd194;
    end else if (y >= 9'd185 && y < 9'd194) begin
        function_slot = 4'd8;
        function_glyph_y = y - 9'd185;
    end else if (y >= 9'd176 && y < 9'd185) begin
        function_slot = 4'd7;
        function_glyph_y = y - 9'd176;
    end else if (y >= 9'd167 && y < 9'd176) begin
        function_slot = 4'd6;
        function_glyph_y = y - 9'd167;
    end else if (y >= 9'd158 && y < 9'd167) begin
        function_slot = 4'd5;
        function_glyph_y = y - 9'd158;
    end else if (y >= 9'd149 && y < 9'd158) begin
        function_slot = 4'd4;
        function_glyph_y = y - 9'd149;
    end else if (y >= 9'd140 && y < 9'd149) begin
        function_slot = 4'd3;
        function_glyph_y = y - 9'd140;
    end else if (y >= 9'd131 && y < 9'd140) begin
        function_slot = 4'd2;
        function_glyph_y = y - 9'd131;
    end else if (y >= 9'd122 && y < 9'd131) begin
        function_slot = 4'd1;
        function_glyph_y = y - 9'd122;
    end else if (y >= 9'd113 && y < 9'd122) begin
        function_slot = 4'd0;
        function_glyph_y = y - 9'd113;
    end
end

assign function_addr = (y >= 9'd113 && y < 9'd203) ?
    (function_base + {3'd0, function_slot}) : 7'd0;

// Two ASCII decimal digits, without division or modulo.
function [15:0] decimal2;
    input [6:0] n;
    reg [6:0] remainder;
    reg [3:0] tens;
    begin
        remainder = n;
        tens = 4'd0;
        if (remainder >= 7'd90) begin
            tens = 4'd9;
            remainder = remainder - 7'd90;
        end else if (remainder >= 7'd80) begin
            tens = 4'd8;
            remainder = remainder - 7'd80;
        end else if (remainder >= 7'd70) begin
            tens = 4'd7;
            remainder = remainder - 7'd70;
        end else if (remainder >= 7'd60) begin
            tens = 4'd6;
            remainder = remainder - 7'd60;
        end else if (remainder >= 7'd50) begin
            tens = 4'd5;
            remainder = remainder - 7'd50;
        end else if (remainder >= 7'd40) begin
            tens = 4'd4;
            remainder = remainder - 7'd40;
        end else if (remainder >= 7'd30) begin
            tens = 4'd3;
            remainder = remainder - 7'd30;
        end else if (remainder >= 7'd20) begin
            tens = 4'd2;
            remainder = remainder - 7'd20;
        end else if (remainder >= 7'd10) begin
            tens = 4'd1;
            remainder = remainder - 7'd10;
        end
        decimal2 = {4'h3, tens, 4'h3, remainder[3:0]};
    end
endfunction

function [15:0] address_text;
    input [7:0] n;
    reg [7:0] last_two;
    begin
        last_two = n;
        if (last_two >= 8'd200) last_two = last_two - 8'd200;
        if (last_two >= 8'd100) last_two = last_two - 8'd100;
        address_text = decimal2(last_two[6:0]);
    end
endfunction

function [23:0] instruction_name;
    input [3:0] opcode;
    begin
        case (opcode)
            `OP_CONST: instruction_name = "PSH";
            `OP_X: instruction_name = "PSX";
            `OP_ADD: instruction_name = "ADD";
            `OP_SUB: instruction_name = "SUB";
            `OP_MUL: instruction_name = "MUL";
            `OP_DIV: instruction_name = "DIV";
            `OP_NEG: instruction_name = "NEG";
            `OP_POW: instruction_name = "POW";
            `OP_END: instruction_name = "END";
            default: instruction_name = "---";
        endcase
    end
endfunction

function [23:0] node_name;
    input [3:0] opcode;
    begin
        case (opcode)
            `OP_CONST: node_name = "NUM";
            `OP_X: node_name = "VAR";
            `OP_ADD: node_name = "ADD";
            `OP_SUB: node_name = "SUB";
            `OP_MUL: node_name = "MUL";
            `OP_DIV: node_name = "DIV";
            `OP_NEG: node_name = "NEG";
            `OP_POW: node_name = "POW";
            default: node_name = "---";
        endcase
    end
endfunction

// Double-dabble converts a 14-bit unsigned integer into four BCD digits.
function [15:0] bcd4;
    input [13:0] binary;
    reg [15:0] bcd;
    integer bit_index;
    begin
        bcd = 16'd0;
        for (bit_index = 13; bit_index >= 0; bit_index = bit_index - 1) begin
            if (bcd[3:0] >= 5) bcd[3:0] = bcd[3:0] + 4'd3;
            if (bcd[7:4] >= 5) bcd[7:4] = bcd[7:4] + 4'd3;
            if (bcd[11:8] >= 5) bcd[11:8] = bcd[11:8] + 4'd3;
            if (bcd[15:12] >= 5) bcd[15:12] = bcd[15:12] + 4'd3;
            bcd = {bcd[14:0], binary[bit_index]};
        end
        bcd4 = bcd;
    end
endfunction

function [7:0] ascii_digit;
    input [3:0] value;
    begin
        ascii_digit = {4'h3, value};
    end
endfunction

function [39:0] integer_text;
    input [11:0] n;
    reg [11:0] magnitude;
    reg [15:0] digits;
    begin
        magnitude = n[11] ? -n : n;
        digits = bcd4({2'b00, magnitude});
        integer_text = {
            n[11] ? "-" : " ",
            magnitude >= 12'd1000 ? ascii_digit(digits[15:12]) : " ",
            magnitude >= 12'd100 ? ascii_digit(digits[11:8]) : " ",
            magnitude >= 12'd10 ? ascii_digit(digits[7:4]) : " ",
            ascii_digit(digits[3:0])
        };
    end
endfunction

// Format signed Q12.12 numbers in seven characters.
function [55:0] fixed_text;
    input [23:0] raw;
    reg [23:0] magnitude;
    reg [11:0] whole;
    reg [13:0] fraction;
    reg [25:0] fraction_scaled;
    reg [15:0] whole_digits, fraction_digits;
    reg [7:0] sign_char;
    begin
        magnitude = raw[23] ? -raw : raw;
        whole = magnitude[23:12];
        fraction_scaled = {14'd0, magnitude[11:0]} * 26'd10000;
        fraction = fraction_scaled >> 12;
        whole_digits = bcd4({2'd0, whole});
        fraction_digits = bcd4(fraction);
        sign_char = raw[23] ? "-" : " ";

        if (magnitude[11:0] == 0) begin
            fixed_text = {"  ", integer_text(raw[23:12])};
        end else if (whole >= 12'd1000) begin
            fixed_text = {sign_char,
                ascii_digit(whole_digits[15:12]), ascii_digit(whole_digits[11:8]),
                ascii_digit(whole_digits[7:4]), ascii_digit(whole_digits[3:0]), ".",
                ascii_digit(fraction_digits[15:12])};
        end else if (whole >= 12'd100) begin
            fixed_text = {sign_char,
                ascii_digit(whole_digits[11:8]), ascii_digit(whole_digits[7:4]),
                ascii_digit(whole_digits[3:0]), ".",
                ascii_digit(fraction_digits[15:12]), ascii_digit(fraction_digits[11:8])};
        end else if (whole >= 12'd10) begin
            fixed_text = {sign_char,
                ascii_digit(whole_digits[7:4]), ascii_digit(whole_digits[3:0]), ".",
                ascii_digit(fraction_digits[15:12]), ascii_digit(fraction_digits[11:8]),
                ascii_digit(fraction_digits[7:4])};
        end else begin
            fixed_text = {sign_char, ascii_digit(whole_digits[3:0]), ".",
                ascii_digit(fraction_digits[15:12]), ascii_digit(fraction_digits[11:8]),
                ascii_digit(fraction_digits[7:4]), ascii_digit(fraction_digits[3:0])};
        end
    end
endfunction

wire [3:0] node_op = function_word[27:24];
wire is_binary = (node_op >= `OP_ADD && node_op <= `OP_DIV);
wire is_unary = (node_op == `OP_NEG || node_op == `OP_POW);
wire [15:0] left_text = is_binary ? address_text({1'b0, function_word[13:7]}) :
    is_unary ? address_text({1'b0, function_word[6:0]}) : "--";
wire [15:0] right_text = is_binary ? address_text({1'b0, function_word[6:0]}) : "--";
// Format numeric values before they reach the per-pixel character decoder.
// Data is stable long before its text field is scanned on each VGA row.
reg [55:0] value_text;

wire [15:0] program_address = address_text(program_row);
wire [23:0] program_opcode_text = instruction_name(program_word[27:24]);
reg [55:0] program_value_text;
wire [15:0] stack_address = address_text({1'b0, stack_addr});
wire [15:0] stack_node_text = address_text({1'b0, stack_node});
wire [15:0] function_address = address_text({1'b0, function_addr});
wire [23:0] function_op_text = node_name(node_op);
wire [15:0] used_address = address_text(program_count);
reg [39:0] operand_value;

always @(posedge clk) begin
    value_text <= (node_op == `OP_CONST) ? fixed_text(function_word[23:0]) :
        (node_op == `OP_X) ? "      X" :
        (node_op == `OP_POW) ? {"     ", decimal2({3'd0, function_word[10:7]})} : "     --";

    program_value_text <= (program_word[27:24] == `OP_CONST) ? fixed_text(program_word[23:0]) :
        (program_word[27:24] == `OP_POW) ? {"     ", decimal2({3'd0, program_word[3:0]})} : "       ";

    operand_value <= selected == 4'd0 ? integer_text(number) :
        {"   ", decimal2({3'd0, exponent})};
end

function [34:0] glyph;
    input [7:0] ch;
    begin
        case (ch)
            "A": glyph = 35'b01110100011000111111100011000110001;
            "B": glyph = 35'b11110100011000111110100011000111110;
            "C": glyph = 35'b01111100001000010000100001000001111;
            "D": glyph = 35'b11110100011000110001100011000111110;
            "E": glyph = 35'b11111100001000011110100001000011111;
            "F": glyph = 35'b11111100001000011110100001000010000;
            "G": glyph = 35'b01110100011000010111100011000101110;
            "H": glyph = 35'b10001100011000111111100011000110001;
            "I": glyph = 35'b11111001000010000100001000010011111;
            "J": glyph = 35'b00111000100001000010100101001001100;
            "K": glyph = 35'b10001100101010011000101001001010001;
            "L": glyph = 35'b10000100001000010000100001000011111;
            "M": glyph = 35'b10001110111010110101100011000110001;
            "N": glyph = 35'b10001110011010110011100011000110001;
            "O": glyph = 35'b01110100011000110001100011000101110;
            "P": glyph = 35'b11110100011000111110100001000010000;
            "Q": glyph = 35'b01110100011000110001101011001001101;
            "R": glyph = 35'b11110100011000111110101001001010001;
            "S": glyph = 35'b01111100001000001110000010000111110;
            "T": glyph = 35'b11111001000010000100001000010000100;
            "U": glyph = 35'b10001100011000110001100011000101110;
            "V": glyph = 35'b10001100011000110001100010101000100;
            "W": glyph = 35'b10001100011000110101101011101110001;
            "X": glyph = 35'b10001100010101000100010101000110001;
            "Y": glyph = 35'b10001100010101000100001000010000100;
            "Z": glyph = 35'b11111000010001000100010001000011111;
            "0": glyph = 35'b01110100011001110101110011000101110;
            "1": glyph = 35'b00100011000010000100001000010001110;
            "2": glyph = 35'b01110100010000100010001000100011111;
            "3": glyph = 35'b11110000010000101110000010000111110;
            "4": glyph = 35'b00010001100101010010111110001000010;
            "5": glyph = 35'b11111100001000011110000010000111110;
            "6": glyph = 35'b01110100001000011110100011000101110;
            "7": glyph = 35'b11111000010001000100010000100001000;
            "8": glyph = 35'b01110100011000101110100011000101110;
            "9": glyph = 35'b01110100011000101111000010000101110;
            ".": glyph = 35'b00000000000000000000000000011000110;
            "-": glyph = 35'b00000000000000011111000000000000000;
            ":": glyph = 35'b00000001000010000000001000010000000;
            "/": glyph = 35'b00001000100001000100010000100010000;
            ">": glyph = 35'b10000110001110011110111001100010000;
            "^": glyph = 35'b00100011101111100100001000010000000;
            "v": glyph = 35'b00000001000010000100111110111000100;
            " ": glyph = 35'b00000000000000000000000000000000000;
            default: glyph = 0;
        endcase
    end
endfunction

localparam [4:0] LABEL_TITLE = 5'd1;
localparam [4:0] LABEL_INSTR = 5'd2;
localparam [4:0] LABEL_PROGRAM = 5'd3;
localparam [4:0] LABEL_STACK = 5'd4;
localparam [4:0] LABEL_ERROR = 5'd5;
localparam [4:0] LABEL_FUNCTION = 5'd6;
localparam [4:0] LABEL_SELECT = 5'd7;
localparam [4:0] LABEL_INSERT = 5'd8;
localparam [4:0] LABEL_REMOVE = 5'd9;
localparam [4:0] LABEL_USED = 5'd10;
localparam [4:0] LABEL_HDR_ADDR = 5'd11;
localparam [4:0] LABEL_HDR_OP = 5'd12;
localparam [4:0] LABEL_HDR_LEFT = 5'd13;
localparam [4:0] LABEL_HDR_RIGHT = 5'd14;
localparam [4:0] LABEL_HDR_VAL = 5'd15;

function [7:0] label_char;
    input [4:0] name;
    input [4:0] index;
    reg [127:0] label_word;
    begin
        label_word = 128'd0;
        case (name)
            LABEL_TITLE: label_word = "PHR-64          ";
            LABEL_INSTR: label_word = "INSTR           ";
            LABEL_PROGRAM: label_word = "PROGRAM MEMORY  ";
            LABEL_STACK: label_word = "STACK           ";
            LABEL_ERROR: label_word = "ERROR           ";
            LABEL_FUNCTION: label_word = "FUNCTION MEMORY ";
            LABEL_SELECT: label_word = "^v SELECT       ";
            LABEL_INSERT: label_word = "INSERT          ";
            LABEL_REMOVE: label_word = "REMOVE          ";
            LABEL_HDR_ADDR: label_word = "ADR             ";
            LABEL_HDR_OP: label_word = "OP              ";
            LABEL_HDR_LEFT: label_word = "L               ";
            LABEL_HDR_RIGHT: label_word = "R               ";
            LABEL_HDR_VAL: label_word = "VAL             ";
            default: label_word = "                ";
        endcase
        if (index < 5'd16)
            label_char = label_word[(15-index)*8 +: 8];
        else
            label_char = " ";
    end
endfunction

// Unlike the old text_line bus, one character is selected per pixel.
localparam [2:0] TEXT_NONE = 3'd0,
                 TEXT_LABEL = 3'd1,
                 TEXT_MENU = 3'd2,
                 TEXT_PROGRAM = 3'd3,
                 TEXT_STACK = 3'd4,
                 TEXT_FUNC_ADDR = 3'd5,
                 TEXT_FUNC_OP = 3'd6,
                 TEXT_FUNC_LEFT = 3'd7;
// Function right and value are selected with the field signal below.
localparam [2:0] FIELD_RIGHT = 3'd1, FIELD_VALUE = 3'd2,
                 FIELD_USED = 3'd3, FIELD_OPERAND = 3'd4;

reg [2:0] text_kind;
reg [2:0] text_field;
reg [4:0] label_id;
reg [3:0] menu_index;
reg [8:0] menu_y;
reg [6:0] tx; // At most 96 logical pixels per text field
reg [2:0] ty; // Seven glyph rows
reg text_active;

// Predecode the instruction rows. Each label is seven pixels high.
always @* begin
    menu_index = 4'd0;
    menu_y = 9'd49;
    if (y >= 9'd169) begin
        menu_index = 4'd8;
        menu_y = 9'd169;
    end else if (y >= 9'd154) begin
        menu_index = 4'd7;
        menu_y = 9'd154;
    end else if (y >= 9'd139) begin
        menu_index = 4'd6;
        menu_y = 9'd139;
    end else if (y >= 9'd124) begin
        menu_index = 4'd5;
        menu_y = 9'd124;
    end else if (y >= 9'd109) begin
        menu_index = 4'd4;
        menu_y = 9'd109;
    end else if (y >= 9'd94) begin
        menu_index = 4'd3;
        menu_y = 9'd94;
    end else if (y >= 9'd79) begin
        menu_index = 4'd2;
        menu_y = 9'd79;
    end else if (y >= 9'd64) begin
        menu_index = 4'd1;
        menu_y = 9'd64;
    end
end

// All text areas retain their existing positions and clipping.
always @* begin
    text_kind = TEXT_NONE;
    text_field = 3'd0;
    label_id = 5'd0;
    tx = 9'd0;
    ty = 9'd0;
    text_active = 1'b0;
    if (x >= 9'd13 && x < 9'd85 && y >= 9'd5 && y < 9'd19) begin
        text_kind = TEXT_LABEL;
        tx = (x - 9'd13) >> 1;
        ty = (y - 9'd5) >> 1;
        text_active = 1'b1;
        label_id = LABEL_TITLE;
    end
    if (x >= 9'd12 && x < 9'd42 && y >= 9'd32 && y < 9'd39) begin
        text_kind = TEXT_LABEL;
        tx = x - 9'd12;
        ty = y - 9'd32;
        text_active = 1'b1;
        label_id = LABEL_INSTR;
    end
    if (x >= 9'd80 && x < 9'd164 && y >= 9'd32 && y < 9'd39) begin
        text_kind = TEXT_LABEL;
        tx = x - 9'd80;
        ty = y - 9'd32;
        text_active = 1'b1;
        label_id = LABEL_PROGRAM;
    end
    if (x >= 9'd198 && x < 9'd228 && y >= 9'd32 && y < 9'd39) begin
        text_kind = TEXT_LABEL;
        tx = x - 9'd198;
        ty = y - 9'd32;
        text_active = 1'b1;
        label_id = LABEL_STACK;
    end
    if (x >= 9'd24 && x < 9'd42 && y >= 9'd49 && y < 9'd176 && (y - menu_y) < 9'd7) begin
        text_kind = TEXT_MENU;
        tx = x - 9'd24;
        ty = y - menu_y;
        text_active = 1'b1;
    end
    if (x >= 9'd84 && x < 9'd174 && y >= 9'd49 && y < 9'd192 && program_glyph_y < 9'd7 && program_row < program_count) begin
        text_kind = TEXT_PROGRAM;
        tx = x - 9'd84;
        ty = program_glyph_y;
        text_active = 1'b1;
    end
    if (x >= 9'd90 && x < 9'd168 && y >= 9'd201 && y < 9'd208) begin
        text_kind = TEXT_LABEL;
        tx = x - 9'd90;
        ty = y - 9'd201;
        text_active = 1'b1;
        text_field = FIELD_USED;
    end
    if (editing_operand && x >= 9'd12 && x < 9'd66 && y >= 9'd191 && y < 9'd198) begin
        text_kind = TEXT_LABEL;
        tx = x - 9'd12;
        ty = y - 9'd191;
        text_active = 1'b1;
        text_field = FIELD_OPERAND;
    end
    if (build_error && !editing_operand && x >= 9'd12 && x < 9'd66 && y >= 9'd191 && y < 9'd198) begin
        text_kind = TEXT_LABEL;
        tx = x - 9'd12;
        ty = y - 9'd191;
        text_active = 1'b1;
        label_id = LABEL_ERROR;
    end
    if (x >= 9'd196 && x < 9'd286 && y >= 9'd89 && y < 9'd96) begin
        text_kind = TEXT_LABEL;
        tx = x - 9'd196;
        ty = y - 9'd89;
        text_active = 1'b1;
        label_id = LABEL_FUNCTION;
    end
    if (y >= 9'd102 && y < 9'd109) begin
        if (x >= 9'd193 && x < 9'd213) begin
            text_kind = TEXT_LABEL;
            label_id = LABEL_HDR_ADDR;
            tx = x - 9'd193;
            text_active = 1'b1;
        end else if (x >= 9'd216 && x < 9'd226) begin
            text_kind = TEXT_LABEL;
            label_id = LABEL_HDR_OP;
            tx = x - 9'd216;
            text_active = 1'b1;
        end else if (x >= 9'd230 && x < 9'd250) begin
            text_kind = TEXT_LABEL;
            label_id = LABEL_HDR_LEFT;
            tx = x - 9'd230;
            text_active = 1'b1;
        end else if (x >= 9'd251 && x < 9'd276) begin
            text_kind = TEXT_LABEL;
            label_id = LABEL_HDR_RIGHT;
            tx = x - 9'd251;
            text_active = 1'b1;
        end else if (x >= 9'd297 && x < 9'd312) begin
            text_kind = TEXT_LABEL;
            label_id = LABEL_HDR_VAL;
            tx = x - 9'd297;
            text_active = 1'b1;
        end
        ty = y - 9'd102;
    end
    if (stack_valid && stack_row < stack_count && x >= 9'd202 && x < 9'd298 && y >= 9'd46 && y < 9'd76 && stack_glyph_y < 4'd7) begin
        text_kind = TEXT_STACK;
        tx = x - 9'd202;
        ty = stack_glyph_y;
        text_active = 1'b1;
    end
    if (function_valid && x >= 9'd193 && x < 9'd313 &&
        y >= 9'd113 && y < 9'd203 && function_glyph_y < 4'd7) begin
        if (x >= 9'd198 && x < 9'd208) begin
            text_kind = TEXT_FUNC_ADDR;
            text_field = 0;
            tx = x - 9'd198;
            text_active = 1'b1;
        end else if (x >= 9'd214 && x < 9'd229) begin
            text_kind = TEXT_FUNC_OP;
            text_field = 0;
            tx = x - 9'd214;
            text_active = 1'b1;
        end else if (x >= 9'd235 && x < 9'd245) begin
            text_kind = TEXT_FUNC_LEFT;
            text_field = 0;
            tx = x - 9'd235;
            text_active = 1'b1;
        end else if (x >= 9'd258 && x < 9'd268) begin
            text_kind = TEXT_FUNC_LEFT;
            text_field = FIELD_RIGHT;
            tx = x - 9'd258;
            text_active = 1'b1;
        end else if (x >= 9'd277 && x < 9'd312) begin
            text_kind = TEXT_FUNC_LEFT;
            text_field = FIELD_VALUE;
            tx = x - 9'd277;
            text_active = 1'b1;
        end
        ty = {5'd0, function_glyph_y};
    end
    if (x >= 9'd14 && x < 9'd68 && y >= 9'd225 && y < 9'd232) begin
        text_kind = TEXT_LABEL;
        tx = x - 9'd14;
        ty = y - 9'd225;
        text_active = 1'b1;
        label_id = LABEL_SELECT;
    end
    if (x >= 9'd133 && x < 9'd187 && y >= 9'd225 && y < 9'd232) begin
        text_kind = TEXT_LABEL;
        tx = x - 9'd133;
        ty = y - 9'd225;
        text_active = 1'b1;
        label_id = LABEL_INSERT;
    end
    if (x >= 9'd237 && x < 9'd291 && y >= 9'd225 && y < 9'd232) begin
        text_kind = TEXT_LABEL;
        tx = x - 9'd237;
        ty = y - 9'd225;
        text_active = 1'b1;
        label_id = LABEL_REMOVE;
    end
    if (focus == 2'd0 && x >= 9'd13 && x < 9'd19 && y >= select_y + 9'd3 && y < select_y + 9'd10) begin
        text_kind = TEXT_LABEL;
        tx = x - 9'd13;
        ty = y - select_y - 9'd3;
        text_active = 1'b1;
        label_id = 5'd0; // The selector is a single ">".
    end
end

// Character-cell decoding uses fixed comparisons rather than /5 or /6.
// Only the first sixteen cells can contain visible text in these regions.
wire font_five = x >= 9'd193 && x < 9'd313 &&
    y >= 9'd102 && y < 9'd203;
reg [4:0] char_index;
reg [2:0] glyph_x;
reg [6:0] char_origin;
reg [6:0] glyph_offset;
integer cell;

always @* begin
    char_index = 5'd0;
    char_origin = 9'd0;
    for (cell = 1; cell < 16; cell = cell + 1) begin
        if ((font_five && tx >= cell * 5) ||
            (!font_five && tx >= cell * 6)) begin
            char_index = cell;
            char_origin = font_five ? cell * 5 : cell * 6;
        end
    end
    glyph_offset = tx - char_origin;
    glyph_x = glyph_offset[2:0];
end

reg [7:0] ch;
reg [34:0] dots;
reg [2:0] glyph_y;
reg [23:0] menu_name;

// Decode just the character under the pixel, not a whole text line.
always @* begin
    ch = " ";
    menu_name = 24'd0;

    case (text_kind)
        TEXT_LABEL: begin
            if (text_field == FIELD_USED) begin
                case (char_index)
                    0: ch = "U";
                    1: ch = "S";
                    2: ch = "E";
                    3: ch = "D";
                    4: ch = ":";
                    5: ch = " ";
                    6: ch = used_address[15:8];
                    7: ch = used_address[7:0];
                    8: ch = "/";
                    9: ch = "6";
                    10: ch = "4";
                    default: ch = " ";
                endcase
            end else if (text_field == FIELD_OPERAND) begin
                case (char_index)
                    0: ch = "V";
                    1: ch = "A";
                    2: ch = "L";
                    3: ch = " ";
                    4: ch = operand_value[39:32];
                    5: ch = operand_value[31:24];
                    6: ch = operand_value[23:16];
                    7: ch = operand_value[15:8];
                    8: ch = operand_value[7:0];
                    default: ch = " ";
                endcase
            end else if (label_id == 5'd0) begin
                ch = (char_index == 0) ? ">" : " ";
            end else begin
                ch = label_char(label_id, char_index);
            end
        end
        TEXT_MENU: begin
            menu_name = instruction_name(menu_index == 4'd8 ? `OP_END : menu_index);
            case (char_index)
                0: ch = menu_name[23:16];
                1: ch = menu_name[15:8];
                2: ch = menu_name[7:0];
                default: ch = " ";
            endcase
        end
        TEXT_PROGRAM: begin
            case (char_index)
                0: ch = program_address[15:8];
                1: ch = program_address[7:0];
                3: ch = program_opcode_text[23:16];
                4: ch = program_opcode_text[15:8];
                5: ch = program_opcode_text[7:0];
                7: ch = program_value_text[55:48];
                8: ch = program_value_text[47:40];
                9: ch = program_value_text[39:32];
                10: ch = program_value_text[31:24];
                11: ch = program_value_text[23:16];
                12: ch = program_value_text[15:8];
                13: ch = program_value_text[7:0];
                default: ch = " ";
            endcase
        end
        TEXT_STACK: begin
            case (char_index)
                0: ch = stack_address[15:8];
                1: ch = stack_address[7:0];
                9: ch = "N";
                10: ch = "O";
                11: ch = "D";
                12: ch = "E";
                14: ch = stack_node_text[15:8];
                15: ch = stack_node_text[7:0];
                default: ch = " ";
            endcase
        end
        TEXT_FUNC_ADDR: begin
            case (char_index)
                0: ch = function_address[15:8];
                1: ch = function_address[7:0];
                default: ch = " ";
            endcase
        end
        TEXT_FUNC_OP: begin
            case (char_index)
                0: ch = function_op_text[23:16];
                1: ch = function_op_text[15:8];
                2: ch = function_op_text[7:0];
                default: ch = " ";
            endcase
        end
        TEXT_FUNC_LEFT: begin
            if (text_field == FIELD_RIGHT) begin
                if (char_index == 0) ch = right_text[15:8];
                if (char_index == 1) ch = right_text[7:0];
            end else if (text_field == FIELD_VALUE) begin
                case (char_index)
                    0: ch = value_text[55:48];
                    1: ch = value_text[47:40];
                    2: ch = value_text[39:32];
                    3: ch = value_text[31:24];
                    4: ch = value_text[23:16];
                    5: ch = value_text[15:8];
                    6: ch = value_text[7:0];
                    default: ch = " ";
                endcase
            end else begin
                if (char_index == 0) ch = left_text[15:8];
                if (char_index == 1) ch = left_text[7:0];
            end
        end
        default: ch = " ";
    endcase

    glyph_y = ty[2:0];
    dots = glyph(ch);
end

// Panel borders, headings and highlights are separate from the font.
always @* begin
    // Menu panels are always drawn, even when the graph grid is disabled.
    shade = 8'd235;
    // Instruction menu.
    if (x >= 6 && x <= 68 && y >= 27 && y <= 212) begin
        shade = 8'd0;
        if (x >= 8 && x <= 66 && y >= 29 && y <= 210) shade = 8'd235;
        if (x >= 8 && x <= 66 && y >= 29 && y <= 42) shade = 8'd184;
        if (x >= 8 && x <= 66 && y >= 42 && y <= 43) shade = 8'd0;
    end

    // Program Memory, including its USED footer.
    if (x >= 74 && x <= 185 && y >= 27 && y <= 212) begin
        shade = 8'd0;
        if (x >= 76 && x <= 183 && y >= 29 && y <= 210) shade = 8'd235;
        if (x >= 76 && x <= 183 && y >= 29 && y <= 42) shade = 8'd184;
        if (x >= 76 && x <= 183 && y >= 42 && y <= 43) shade = 8'd0;
        if (x >= 76 && x <= 183 && y >= 197 && y <= 210) shade = 8'd184;
        if (x >= 76 && x <= 183 && y >= 197 && y <= 198) shade = 8'd0;
    end

    // Stack panel.
    if (x >= 190 && x <= 315 && y >= 27 && y <= 80) begin
        shade = 8'd0;
        if (x >= 192 && x <= 313 && y >= 29 && y <= 78) shade = 8'd235;
        if (x >= 192 && x <= 313 && y >= 29 && y <= 42) shade = 8'd184;
        if (x >= 192 && x <= 313 && y >= 42 && y <= 43) shade = 8'd0;
    end

    // Function Memory panel.
    if (x >= 190 && x <= 315 && y >= 85 && y <= 212) begin
        shade = 8'd0;
        if (x >= 192 && x <= 313 && y >= 87 && y <= 210) shade = 8'd235;
        if (x >= 192 && x <= 313 && y >= 87 && y <= 98) shade = 8'd184;
        if (x >= 192 && x <= 313 && y >= 98 && y <= 99) shade = 8'd0;
        if (x >= 193 && x <= 312 && y == 110) shade = 8'd0;
    end

    // Footer and title rule.
    if (x >= 6 && x <= 315 && y >= 220 && y <= 236) begin
        shade = 8'd0;
        if (x >= 8 && x <= 313 && y >= 222 && y <= 234) shade = 8'd235;
    end
    if (x >= 102 && x <= 315 && y >= 12 && y <= 13) shade = 8'd0;

    if (focus == 2'd0 && x >= 9'd10 && x <= 9'd64 &&
        y >= select_y && y <= select_y + 9'd12) shade = 8'd166;
    if (focus == 2'd1 && x >= 9'd192 && x <= 9'd313 &&
        y >= 9'd29 && y <= 9'd41) shade = 8'd112;
    if (focus == 2'd2 && x >= 9'd192 && x <= 9'd313 &&
        y >= 9'd87 && y <= 9'd97) shade = 8'd112;

    if (text_active && char_index < 5'd16 &&
        glyph_x < 3'd5 && glyph_y < 3'd7 &&
        dots[34 - (glyph_y * 5 + glyph_x)]) shade = 8'd0;

    if (dark_mode) shade = 8'd255 - shade;
end
endmodule

module symbolic_stack(
    clk,
    reset,
    action,
    push_addr,
    left_addr,
    right_addr,
    depth,
    display_addr,
    display_node
);
 
input wire clk; // Clock for stack updates
input wire reset; // Clears the stack
input wire [1:0] action; // 0 hold, 1 push, 2 replace top, 3 replace top two
input wire [6:0] push_addr; // Node address to push or write back
output wire [6:0] left_addr; // Second item from the top
output wire [6:0] right_addr; // Top item on the stack
output wire [5:0] depth; // Current number of entries in the stack
input wire [6:0] display_addr; // Stack address used for VGA display
output wire [6:0] display_node; // Node address shown for the requested display row
 
reg [6:0] entries [0:31];
reg [5:0] count;
 
wire [4:0] top_index;
wire [4:0] second_index;
wire [4:0] shown_index;
 
assign top_index = count[4:0] - 5'd1;
assign second_index = count[4:0] - 5'd2;
assign shown_index = display_addr[4:0];
 
assign depth = count;
 
assign display_node = ({1'b0, display_addr} < count) ? entries[shown_index] : 7'd0;
assign right_addr = (count != 0) ? entries[top_index] : 7'd0;
assign left_addr = (count >= 2) ? entries[second_index] : 7'd0;
 
always @(posedge clk or posedge reset) begin
    if (reset) begin
        count <= 0;
    end else begin
        case (action)
            2'd1: begin
                if (count < 32) begin
                    entries[count[4:0]] <= push_addr;
                    count <= count + 6'd1;
                end
            end
 
            2'd2: begin
                if (count >= 1) begin
                    entries[top_index] <= push_addr;
                end
            end
 
            2'd3: begin
                if (count >= 2) begin
                    entries[second_index] <= push_addr;
                    count <= count - 6'd1;
                end
            end
 
            default: begin
            end
        endcase
    end
end
 
endmodule

module expression_tree_builder (
    clk,
    reset,
    start,
    instruction_addr,
    instruction,
    function_we,
    function_waddr,
    function_wdata,
    root_addr,
    node_count,
    ready,
    error,
    stack_depth,
    program_length,
    busy,
    stack_read_addr,
    stack_read_node,
    reciprocal_match
);
 
input wire clk; // Clock for building the expression tree
input wire reset; // Resets the builder
input wire start; // Starts a new build from the first instruction
output wire [6:0] instruction_addr; // Address sent to Program Memory
input wire [27:0] instruction; // Instruction returned by synchronous Program Memory
output reg function_we; // Writes a new node to Function Memory
output reg [6:0] function_waddr; // Address of the node being written
output reg [27:0] function_wdata; // Encoded node to store
output reg [6:0] root_addr; // Root node of a completed expression
output reg [7:0] node_count; // Number of nodes created
output reg ready; // Completed program has a valid root
output reg error; // Invalid instruction sequence
output wire [5:0] stack_depth; // Number of addresses on the symbolic stack
input wire [7:0] program_length; // Number of stored instructions, including END
output wire busy; // Builder is clearing, fetching, or executing
input wire [6:0] stack_read_addr; // Stack address requested by the menu
output wire [6:0] stack_read_node; // Node reference returned to the menu
output wire reciprocal_match; // True when the completed tree represents 1/x
 
localparam [1:0] ST_IDLE = 2'd0;
localparam [1:0] ST_CLEAR = 2'd1;
localparam [1:0] ST_FETCH = 2'd2;
localparam [1:0] ST_EXEC = 2'd3;
 
reg [1:0] state;
reg [5:0] pc;
reg stack_clear;
reg reciprocal_candidate;
reg [1:0] stack_action;
reg [6:0] stack_push;
 
wire [6:0] left_addr;
wire [6:0] right_addr;
wire [3:0] op = instruction[27:24];
wire [23:0] arg = instruction[23:0];
 
wire push_op = (op == `OP_CONST) || (op == `OP_X);
wire unary_op = (op == `OP_NEG) || (op == `OP_POW);
wire binary_op = (op == `OP_ADD) || (op == `OP_SUB) ||
                 (op == `OP_MUL) || (op == `OP_DIV);
 
wire stack_room = (stack_depth < 6'd32);
wire node_room = (node_count < 8'd64);
wire exponent_valid = (op != `OP_POW) || (arg[23:4] == 20'd0);
 
wire valid_instruction =
    (push_op && stack_room) ||
    (unary_op && stack_depth >= 6'd1 && exponent_valid) ||
    (binary_op && stack_depth >= 6'd2);
 
wire [7:0] pc_extended = {2'b00, pc};
wire stack_reset = reset || stack_clear;
 
assign instruction_addr = {1'b0, pc};
assign busy = (state != ST_IDLE);
assign reciprocal_match = ready && reciprocal_candidate &&
    (node_count == 8'd3) && (root_addr == 7'd2);
 
symbolic_stack stack_inst (
    .clk(clk),
    .reset(stack_reset),
    .action(stack_action),
    .push_addr(stack_push),
    .left_addr(left_addr),
    .right_addr(right_addr),
    .depth(stack_depth),
    .display_addr(stack_read_addr),
    .display_node(stack_read_node)
);
 
// Writes and stack updates happen together on the EXECUTE clock edge.
always @* begin
    function_we = 1'b0;
    function_waddr = node_count[6:0];
    function_wdata = 28'd0;
    stack_action = 2'd0;
    stack_push = node_count[6:0];
 
    if (state == ST_EXEC && !ready && !error &&
        pc_extended < program_length && program_length <= 8'd64 &&
        pc != 6'd63 && node_room && valid_instruction) begin
 
        function_we = 1'b1;
 
        if (push_op) begin
            function_wdata = {op, arg};
            stack_action = 2'd1;
        end else if (unary_op) begin
            stack_action = 2'd2;
 
            if (op == `OP_NEG)
                function_wdata = {op, 17'd0, right_addr};
            else
                function_wdata = {op, 13'd0, arg[3:0], right_addr};
        end else if (binary_op) begin
            function_wdata = {op, 10'd0, left_addr, right_addr};
            stack_action = 2'd3;
        end
    end
end
 
always @(posedge clk or posedge reset) begin
    if (reset) begin
        state <= ST_IDLE;
        stack_clear <= 1'b0;
        reciprocal_candidate <= 1'b1;
        pc <= 6'd0;
        root_addr <= 7'd0;
        node_count <= 8'd0;
        ready <= 1'b0;
        error <= 1'b0;
    end else begin
        stack_clear <= 1'b0;
 
        case (state)
            ST_IDLE: begin
                if (start) begin
                    pc <= 6'd0;
                    root_addr <= 7'd0;
                    node_count <= 8'd0;
                    reciprocal_candidate <= 1'b1;
                    ready <= 1'b0;
                    error <= 1'b0;
                    stack_clear <= 1'b1;
                    state <= ST_CLEAR;
                end
            end
 
            ST_CLEAR: begin
                // The registered reset pulse clears the stack during this state.
                state <= ST_FETCH;
            end
 
            ST_FETCH: begin
                // Program Memory registers the requested instruction at this edge.
                state <= ST_EXEC;
            end
 
            ST_EXEC: begin
                if (program_length > 8'd64) begin
                    error <= 1'b1;
                    state <= ST_IDLE;
                end else if (pc_extended >= program_length) begin
                    // The program is unfinished; show its partial stack and nodes.
                    state <= ST_IDLE;
                end else if (op == `OP_END) begin
                    state <= ST_IDLE;
 
                    if (stack_depth == 6'd1 &&
                        pc_extended + 8'd1 == program_length) begin
                        root_addr <= right_addr;
                        ready <= 1'b1;
                    end else begin
                        error <= 1'b1;
                    end
                end else if (pc == 6'd63) begin
                    // Address 63 is reserved for END.
                    error <= 1'b1;
                    state <= ST_IDLE;
                end else if (function_we) begin
                    // Track the first three nodes as they are built.
                    case (node_count)
                        8'd0: reciprocal_candidate <=
                            (function_wdata == {`OP_CONST, 24'h001000});
                        8'd1: reciprocal_candidate <= reciprocal_candidate &&
                            (function_wdata[27:24] == `OP_X);
                        8'd2: reciprocal_candidate <= reciprocal_candidate &&
                            (function_wdata == {`OP_DIV, 10'd0, 7'd0, 7'd1});
                        default: reciprocal_candidate <= 1'b0;
                    endcase
                    node_count <= node_count + 8'd1;
                    pc <= pc + 6'd1;
                    state <= ST_FETCH;
                end else begin
                    error <= 1'b1;
                    state <= ST_IDLE;
                end
            end
 
            default: begin
                state <= ST_IDLE;
            end
        endcase
    end
end
 
endmodule

module node_memory (
    clk,
    write_enable,
    write_addr,
    write_node,
    read_addr,
    read_node,
    display_addr,
    display_node
);

input wire clk; // Main clock
input wire write_enable; // Allows the builder to store a node
input wire [6:0] write_addr; // Address of the node being written
input wire [27:0] write_node; // New 28-bit node data
input wire [6:0] read_addr; // Node address requested by the evaluator
output wire [27:0] read_node; // Node sent to the evaluator
input wire [6:0] display_addr; // Address requested by the menu
output wire [27:0] display_node; // Node sent to the menu

// Function Memory holds up to 64 nodes, each 28 bits wide.
reg [27:0] nodes [0:63];

// Ignore writes outside the 64-entry memory.
always @(posedge clk) begin
    if (write_enable && !write_addr[6]) begin
        nodes[write_addr[5:0]] <= write_node;
    end
end

// Reads remain asynchronous; invalid addresses return zero.
assign read_node = read_addr[6] ? 28'd0 : nodes[read_addr[5:0]];
assign display_node = display_addr[6] ? 28'd0 : nodes[display_addr[5:0]];

endmodule

module result_memory (
    clk,
    we,
    write_addr,
    write_value,
    left_addr,
    right_addr,
    left_value,
    right_value,
    root_addr,
    root_value
);

input wire clk; // Main clock
input wire we; // Store a calculated node result
input wire [6:0] write_addr; // Address of the result to store
input wire signed [23:0] write_value; // New Q12.12 result
input wire [6:0] left_addr; // Left operand node
input wire [6:0] right_addr; // Right operand node
output wire signed [23:0] left_value; // Left operand value
output wire signed [23:0] right_value; // Right operand value
input wire [6:0] root_addr; // Root node address
output wire signed [23:0] root_value; // Result at the root node

reg signed [23:0] values [0:63];

always @(posedge clk) begin
    if (we && !write_addr[6]) begin
        values[write_addr[5:0]] <= write_value;
    end
end

assign left_value = left_addr[6] ? 24'sd0 : values[left_addr[5:0]];
assign right_value = right_addr[6] ? 24'sd0 : values[right_addr[5:0]];
assign root_value = root_addr[6] ? 24'sd0 : values[root_addr[5:0]];

endmodule

module arithmetic_unit (
    opcode,
    a,
    b,
    exponent,
    value,
    fault
);
 
input wire [3:0] opcode; // Operation selected by the evaluator
input wire signed [23:0] a; // First signed Q12.12 value
input wire signed [23:0] b; // Second signed Q12.12 value
input wire [3:0] exponent; // Kept for compatibility; POW is handled elsewhere
output reg signed [23:0] value; // Result in signed Q12.12 format
output reg fault; // Set for unsupported operations or overflow
 
reg signed [24:0] arithmetic_result;
reg signed [47:0] product;
reg [23:0] result_bits;
reg overflow;
reg supported;
reg multiplication;
 
always @* begin
    arithmetic_result = 25'sd0;
    product = 48'sd0;
    result_bits = 24'd0;
    overflow = 1'b0;
    supported = 1'b1;
    multiplication = 1'b0;
 
    case (opcode)
        `OP_ADD: begin
            arithmetic_result = $signed({a[23], a}) + $signed({b[23], b});
        end
 
        `OP_SUB: begin
            arithmetic_result = $signed({a[23], a}) - $signed({b[23], b});
        end
 
        `OP_NEG: begin
            arithmetic_result = -$signed({a[23], a});
        end
 
        `OP_MUL: begin
            product = $signed(a) * $signed(b);
            multiplication = 1'b1;
        end
 
        // DIV and POW use separate multi-cycle logic in the evaluator.
        default: begin
            supported = 1'b0;
        end
    endcase
 
    if (multiplication) begin
        // Q12.12 multiplication: discard the lowest 12 fractional bits.
        result_bits = product[35:12];
        overflow = (product[47:36] != {12{product[35]}});
    end else begin
        result_bits = arithmetic_result[23:0];
        overflow = (arithmetic_result[24] != arithmetic_result[23]);
    end
 
    fault = !supported || overflow;
    value = fault ? 24'sd0 : $signed(result_bits);
end
 
endmodule

module fixed_point_divider (
    clk,
    reset,
    start,
    numerator,
    denominator,
    busy,
    done,
    fault,
    value
);
 
input wire clk; // Main clock
input wire reset; // Clears the divider
input wire start; // Starts a new division when idle
input wire signed [23:0] numerator; // Q12.12 number being divided
input wire signed [23:0] denominator; // Q12.12 number to divide by
 
output reg busy; // High while division is running
output reg done; // Pulses when division finishes
output reg fault; // Division by zero or result overflow
output reg signed [23:0] value; // Final signed Q12.12 result
 
reg [35:0] dividend_quotient;
reg [24:0] remainder;
reg [23:0] divisor;
reg negative_result;
reg [5:0] cycles_left;
 
// The dividend shifts out while quotient bits shift into the same register.
wire [24:0] trial_remainder = {remainder[23:0], dividend_quotient[35]};
wire subtract_ok = trial_remainder >= {1'b0, divisor};
wire [24:0] remainder_next = subtract_ok
    ? trial_remainder - {1'b0, divisor} : trial_remainder;
wire [35:0] quotient_next = {dividend_quotient[34:0], subtract_ok};
 
// A signed 24-bit result allows magnitudes up to 8388607 or -8388608.
wire overflow = negative_result
    ? (quotient_next > 36'd8388608)
    : (quotient_next > 36'd8388607);
 
wire [23:0] signed_result = negative_result
    ? (~quotient_next[23:0] + 24'd1)
    : quotient_next[23:0];
 
// Use 25 bits so the magnitude of -8388608 is represented correctly.
wire [24:0] numerator_abs = numerator[23]
    ? -$signed({{1{numerator[23]}}, numerator})
    : $signed({1'b0, numerator});
wire [24:0] denominator_abs = denominator[23]
    ? -$signed({{1{denominator[23]}}, denominator})
    : $signed({1'b0, denominator});
 
always @(posedge clk or posedge reset) begin
    if (reset) begin
        dividend_quotient <= 36'd0;
        remainder <= 25'd0;
        divisor <= 24'd0;
        negative_result <= 1'b0;
        cycles_left <= 6'd0;
        busy <= 1'b0;
        done <= 1'b0;
        fault <= 1'b0;
        value <= 24'sd0;
    end else begin
        done <= 1'b0;
 
        if (start && !busy) begin
            fault <= 1'b0;
            value <= 24'sd0;
 
            if (denominator == 24'sd0) begin
                busy <= 1'b0;
                done <= 1'b1;
                fault <= 1'b1;
            end else begin
                dividend_quotient <= {numerator_abs[23:0], 12'b0};
                divisor <= denominator_abs[23:0];
                negative_result <= numerator[23] ^ denominator[23];
                remainder <= 25'd0;
                cycles_left <= 6'd36;
                busy <= 1'b1;
            end
        end else if (busy) begin
            dividend_quotient <= quotient_next;
            remainder <= remainder_next;
            cycles_left <= cycles_left - 6'd1;
 
            if (cycles_left == 6'd1) begin
                busy <= 1'b0;
                done <= 1'b1;
                fault <= overflow;
                value <= overflow ? 24'sd0 : $signed(signed_result);
            end
        end
    end
end
 
endmodule

module expression_evaluator (
    clk,
    reset,
    start,
    x_in,
    root_addr,
    node_count,
    function_raddr,
    function_rdata,
    busy,
    done,
    error,
    y_out
);
 
input wire clk; // Main clock
input wire reset; // Resets the evaluator
input wire start; // Starts evaluating the function
input wire signed [23:0] x_in; // Current x value in Q12.12
input wire [6:0] root_addr; // Final expression node
input wire [7:0] node_count; // Number of nodes to evaluate
output wire [6:0] function_raddr; // Address sent to Function Memory
input wire [27:0] function_rdata; // Node returned by Function Memory
output reg busy; // Evaluation is in progress
output reg done; // Pulses when evaluation finishes
output reg error; // Invalid node or arithmetic overflow
output reg signed [23:0] y_out; // Calculated result in Q12.12
 
localparam [2:0] S_IDLE = 3'd0;
localparam [2:0] S_NODE = 3'd1;
localparam [2:0] S_POW_LOOP = 3'd2;
localparam [2:0] S_POW_WRITE = 3'd3;
localparam [2:0] S_DIV_START = 3'd4;
localparam [2:0] S_DIV_WAIT = 3'd5;
 
reg [2:0] state;
reg [5:0] cursor;
reg signed [23:0] x_saved;
 
reg signed [23:0] power_base;
reg signed [23:0] power_acc;
reg [3:0] power_exponent;
reg [3:0] power_count;
 
wire [3:0] op = function_rdata[27:24];
wire [23:0] arg = function_rdata[23:0];
wire [6:0] left_idx = (op == `OP_POW || op == `OP_NEG)
    ? arg[6:0] : arg[13:7];
wire [6:0] right_idx = arg[6:0];
 
wire signed [23:0] a;
wire signed [23:0] b;
wire signed [23:0] root_result;
 
reg result_we;
reg signed [23:0] result_data;
 
assign function_raddr = {1'b0, cursor};
 
result_memory results (
    .clk(clk),
    .we(result_we),
    .write_addr({1'b0, cursor}),
    .write_value(result_data),
    .left_addr(left_idx),
    .right_addr(right_idx),
    .left_value(a),
    .right_value(b),
    .root_addr(root_addr),
    .root_value(root_result)
);
 
// Ordinary operations and POW use the same ALU multiplier.
wire power_step = (state == S_POW_LOOP);
wire [3:0] alu_opcode = power_step ? `OP_MUL : op;
wire signed [23:0] alu_a = power_step ? power_acc : a;
wire signed [23:0] alu_b = power_step ? power_base : b;
wire signed [23:0] alu_result;
wire alu_fault;
 
arithmetic_unit alu (
    .opcode(alu_opcode),
    .a(alu_a),
    .b(alu_b),
    .exponent(arg[10:7]),
    .value(alu_result),
    .fault(alu_fault)
);
 
wire div_busy;
wire div_done;
wire div_fault;
wire signed [23:0] div_value;
 
fixed_point_divider divider (
    .clk(clk),
    .reset(reset),
    .start(state == S_DIV_START),
    .numerator(a),
    .denominator(b),
    .busy(div_busy),
    .done(div_done),
    .fault(div_fault),
    .value(div_value)
);
 
// The last node may have address 63, so compare using eight bits.
wire last_node = ({2'b00, cursor} + 8'd1 == node_count);
 
// Result Memory writes on the same edge that advances the cursor.
// Use result_data directly if the final result is being written now.
wire signed [23:0] finished_value =
    (root_addr == {1'b0, cursor}) ? result_data : root_result;
 
always @* begin
    result_we = 1'b0;
    result_data = 24'sd0;
 
    if (state == S_NODE) begin
        case (op)
            `OP_X: begin
                result_we = 1'b1;
                result_data = x_saved;
            end
 
            `OP_CONST: begin
                result_we = 1'b1;
                result_data = arg;
            end
 
            `OP_POW: begin
                if (arg[10:7] == 4'd0) begin
                    result_we = 1'b1;
                    result_data = 24'sd4096; // x^0 = 1 in Q12.12
                end
            end
 
            `OP_ADD, `OP_SUB, `OP_MUL, `OP_NEG: begin
                if (!alu_fault) begin
                    result_we = 1'b1;
                    result_data = alu_result;
                end
            end
 
            default: begin
            end
        endcase
    end else if (state == S_POW_WRITE) begin
        result_we = 1'b1;
        result_data = power_acc;
    end else if (state == S_DIV_WAIT && div_done && !div_fault) begin
        result_we = 1'b1;
        result_data = div_value;
    end
end
 
always @(posedge clk or posedge reset) begin
    if (reset) begin
        state <= S_IDLE;
        cursor <= 6'd0;
        x_saved <= 24'sd0;
        power_base <= 24'sd0;
        power_acc <= 24'sd4096;
        power_exponent <= 4'd0;
        power_count <= 4'd0;
        busy <= 1'b0;
        done <= 1'b0;
        error <= 1'b0;
        y_out <= 24'sd0;
    end else begin
        done <= 1'b0;
 
        case (state)
            S_IDLE: begin
                if (start) begin
                    error <= 1'b0;
                    cursor <= 6'd0;
                    x_saved <= x_in;
 
                    if (node_count == 8'd0 || node_count > 8'd64 ||
                        {1'b0, root_addr} >= node_count) begin
                        done <= 1'b1;
                        error <= 1'b1;
                        busy <= 1'b0;
                    end else begin
                        busy <= 1'b1;
                        state <= S_NODE;
                    end
                end
            end
 
            S_NODE: begin
                if (op == `OP_POW && arg[10:7] != 4'd0) begin
                    power_base <= a;
                    power_acc <= 24'sd4096;
                    power_exponent <= arg[10:7];
                    power_count <= 4'd0;
                    state <= S_POW_LOOP;
                end else if (op == `OP_DIV) begin
                    state <= S_DIV_START;
                end else if (!result_we) begin
                    error <= 1'b1;
                    done <= 1'b1;
                    busy <= 1'b0;
                    state <= S_IDLE;
                end
            end
 
            S_DIV_START: begin
                state <= S_DIV_WAIT;
            end
 
            S_DIV_WAIT: begin
                if (div_done && div_fault) begin
                    error <= 1'b1;
                    done <= 1'b1;
                    busy <= 1'b0;
                    state <= S_IDLE;
                end
            end
 
            S_POW_LOOP: begin
                if (alu_fault) begin
                    error <= 1'b1;
                    done <= 1'b1;
                    busy <= 1'b0;
                    state <= S_IDLE;
                end else begin
                    power_acc <= alu_result;
                    power_count <= power_count + 4'd1;
 
                    if (power_count + 4'd1 == power_exponent)
                        state <= S_POW_WRITE;
                end
            end
 
            S_POW_WRITE: begin
                // result_we writes the completed power on this edge.
            end
 
            default: begin
                state <= S_IDLE;
            end
        endcase
 
        // All successful node writes use the same advance/finish logic.
        if (result_we) begin
            if (last_node) begin
                y_out <= finished_value;
                done <= 1'b1;
                busy <= 1'b0;
                state <= S_IDLE;
            end else begin
                cursor <= cursor + 6'd1;
                state <= S_NODE;
            end
        end
    end
end
 
endmodule

module graph_sampler (
    clk,
    reset,
    start,
    reciprocal_mode,
    eval_start,
    eval_x,
    eval_done,
    eval_error,
    eval_y,
    read_column,
    read_row,
    vertical_entry,
    horizontal_entry,
    busy,
    ready,
    done
);

input wire clk; // Main clock
input wire reset; // Clears sampler state
input wire start; // Begins sampling a new function
input wire reciprocal_mode; // Enables dedicated 1/x horizontal sampling
output wire eval_start; // Requests a function evaluation
output wire signed [23:0] eval_x; // Q12.12 x value sent to the evaluator
input wire eval_done; // Evaluator has completed
input wire eval_error; // Evaluator reported an invalid sample
input wire signed [23:0] eval_y; // Returned Q12.12 f(x)
input wire [9:0] read_column; // Pixel column requested by VGA
input wire [9:0] read_row; // Pixel row requested by VGA
output wire [18:0] vertical_entry; // Column's vertical plotting span
output wire [10:0] horizontal_entry; // Reciprocal inverse-plotting sample
output reg busy; // Sampling is in progress
output reg ready; // Pixel samples are available
output reg done; // One-clock completion pulse

    localparam [1:0] IDLE = 2'd0, LAUNCH = 2'd1,
        WAIT_EVAL = 2'd2, STORE = 2'd3;
    reg [1:0] state;
    reg phase;

    // 0 = vertical entries; 1 = inverse horizontal entries
    reg inverse_active;

    // latched at start
    reg [9:0] index;
    reg [1:0] sample;

    // generic function: left / center / right
    reg sample_bad;
    reg signed [18:0] minimum_y, maximum_y;
    reg [18:0] vertical_pending;
    reg [10:0] horizontal_pending;
    reg [18:0] vertical_mem [0:639];
    reg [10:0] horizontal_mem [0:479];

    // VGA scans at 25 MHz and these memories read at 50 MHz. The next
    // graph entry is captured before the VGA output samples its pixel.
    reg [18:0] vertical_read;
    reg [10:0] horizontal_read;

    always @(posedge clk) begin
        vertical_read <= (read_column < 10'd640) ?
            vertical_mem[read_column] : 19'd0;
        horizontal_read <= (read_row < 10'd480 && inverse_active) ?
            horizontal_mem[read_row] : 11'd0;
    end

    assign vertical_entry = vertical_read;
    assign horizontal_entry = horizontal_read;

    // Coordinate accumulator: one screen pixel is exactly 102.4 Q12.12
    // units. The five-step pattern keeps truncation identical to /40.
    reg signed [18:0] coordinate;
    reg [2:0] fifth;
    wire before_origin = phase ? (index < 10'd240) : (index < 10'd320);
    wire large_step = before_origin ?
        (fifth == 3'd0 || fifth == 3'd2) :
        (fifth == 3'd2 || fifth == 3'd4);
    wire signed [18:0] coordinate_step = large_step ? 19'sd103 : 19'sd102;

    // The outer two samples sit half a pixel on either side of the center.
    wire signed [18:0] left_offset =
        ((index < 10'd320 && fifth == 3'd3) ||
         (index > 10'd320 && fifth == 3'd0)) ? -19'sd52 : -19'sd51;
    wire signed [18:0] right_offset =
        ((index < 10'd320 && fifth == 3'd0) ||
         (index > 10'd320 && fifth == 3'd2)) ? 19'sd52 : 19'sd51;

    wire signed [18:0] sample_coordinate = (phase || inverse_active) ? coordinate :
        (sample == 2'd0) ? (coordinate + left_offset) :
        (sample == 2'd2) ? (coordinate + right_offset) : coordinate;

    assign eval_x = {{5{sample_coordinate[18]}}, sample_coordinate};
    assign eval_start = (state == LAUNCH);

    // A full 24-bit Q12.12 output requires 32-bit intermediate scaling.
    // Pixel positions themselves are bounded by +/- 82,240 (19 bits).
    wire signed [31:0] scaled_y = ($signed(eval_y) * 32'sd40) >>> 12;
    wire signed [18:0] screen_y = 19'sd240 - $signed(scaled_y[18:0]);
    wire signed [18:0] screen_x = 19'sd320 + $signed(scaled_y[18:0]);
    wire signed [18:0] min_next = (screen_y < minimum_y) ?
        screen_y : minimum_y;
    wire signed [18:0] max_next = (screen_y > maximum_y) ?
        screen_y : maximum_y;
    wire [8:0] min_clipped = (min_next < 0) ? 9'd0 :
        (min_next > 479 ? 9'd479 : min_next[8:0]);
    wire [8:0] max_clipped = (max_next < 0) ? 9'd0 :
        (max_next > 479 ? 9'd479 : max_next[8:0]);

    // An isolated invalid edge sample is not sufficient to infer continuity.
    // For division by zero, overflow, or any invalid sample: don't draw this column.
    wire generic_valid = !sample_bad && !eval_error &&
        (max_next >= 0) && (min_next < 480);
    wire center_valid = !eval_error && screen_y >= 0 && screen_y < 480;
    wire inverse_valid = !eval_error && screen_x >= 0 && screen_x < 640;

    always @(posedge clk or posedge reset) begin
        if (reset) begin
            state <= IDLE;
            phase <= 1'b0;
            inverse_active <= 1'b0;
            index <= 10'd0;
            sample <= 2'd0;
            sample_bad <= 1'b0;
            minimum_y <= 19'sd0;
            maximum_y <= 19'sd0;
            coordinate <= -19'sd32768;
            fifth <= 3'd0;
            vertical_pending <= 19'd0;
            horizontal_pending <= 11'd0;
            busy <= 1'b0;
            ready <= 1'b0;
            done <= 1'b0;
        end else begin
            done <= 1'b0;
            case (state)
                IDLE: if (start) begin
                    inverse_active <= reciprocal_mode;
                    phase <= 1'b0;
                    index <= 10'd0;
                    sample <= 2'd0;
                    sample_bad <= 1'b0;
                    coordinate <= -19'sd32768;
                    fifth <= 3'd0;
                    busy <= 1'b1;
                    ready <= 1'b0;
                    state <= LAUNCH;
                end
                LAUNCH: state <= WAIT_EVAL;
                WAIT_EVAL: if (eval_done) begin
                    if (phase) begin
                        horizontal_pending <= inverse_valid ?
                            {1'b1, screen_x[9:0]} : 11'd0;
                        state <= STORE;
                    end else if (inverse_active) begin
                        vertical_pending <= center_valid ?
                            {1'b1, screen_y[8:0], screen_y[8:0]} : 19'd0;
                        state <= STORE;
                    end else if (sample == 2'd0) begin
                        minimum_y <= screen_y;
                        maximum_y <= screen_y;
                        sample_bad <= eval_error;
                        sample <= 2'd1;
                        state <= LAUNCH;
                    end else if (sample == 2'd1) begin
                        minimum_y <= min_next;
                        maximum_y <= max_next;
                        sample_bad <= sample_bad || eval_error;
                        sample <= 2'd2;
                        state <= LAUNCH;
                    end else begin
                        vertical_pending <= generic_valid ?
                            {1'b1, min_clipped, max_clipped} : 19'd0;
                        state <= STORE;
                    end
                end
                STORE: begin
                    if (!phase) begin
                        vertical_mem[index] <= vertical_pending;
                        if (index == 10'd639) begin
                            if (inverse_active) begin
                                phase <= 1'b1;
                                index <= 10'd0;
                                coordinate <= 19'sd24576;
                                fifth <= 3'd0;
                                state <= LAUNCH;
                            end else begin
                                ready <= 1'b1;
                                busy <= 1'b0;
                                done <= 1'b1;
                                state <= IDLE;
                            end
                        end else begin
                            index <= index + 10'd1;
                            coordinate <= coordinate + coordinate_step;
                            fifth <= (fifth == 3'd4) ? 3'd0 : fifth + 3'd1;
                            sample <= 2'd0;
                            sample_bad <= 1'b0;
                            state <= LAUNCH;
                        end
                    end else begin
                        horizontal_mem[index] <= horizontal_pending;
                        if (index == 10'd479) begin
                            ready <= 1'b1;
                            busy <= 1'b0;
                            done <= 1'b1;
                            state <= IDLE;
                        end else begin
                            index <= index + 10'd1;
                            coordinate <= coordinate - coordinate_step;
                            fifth <= (fifth == 3'd4) ? 3'd0 : fifth + 3'd1;
                            state <= LAUNCH;
                        end
                    end
                end
                default: state <= IDLE;
            endcase
        end
    end
endmodule

module graph_pixel_renderer (
    px,
    py,
    visible,
    vertical_entry,
    horizontal_entry,
    grid_enable,
    graph_enable,
    color
);

input wire [9:0] px; // Horizontal pixel position
input wire [9:0] py; // Vertical pixel position
input wire visible; // Pixel lies inside the active screen
input wire [18:0] vertical_entry; // Graph's vertical sample for this column
input wire [10:0] horizontal_entry; // Inverse graph sample for this row
input wire grid_enable; // Shows grid lines when enabled
input wire graph_enable; // Draws graph after sampling finishes
output wire [23:0] color; // Output RGB color
 
    localparam [10:0] PIXEL_TOLERANCE = 11'd1;
 
    wire vertical_valid = vertical_entry[18];
    wire [8:0] min_y = vertical_entry[17:9];
    wire [8:0] max_y = vertical_entry[8:0];
 
    wire horizontal_valid = horizontal_entry[10];
    wire [9:0] sample_x = horizontal_entry[9:0];
 
    // A single point is a span with min_y == max_y.
    // Widen before adding so coordinate 1023 plus one fits.
    wire vertical_match = vertical_valid &&
                          ({1'b0, py} + PIXEL_TOLERANCE >= {2'b00, min_y}) &&
                          ({1'b0, py} <= {2'b00, max_y} + PIXEL_TOLERANCE);
 
    wire horizontal_match = horizontal_valid &&
                            ({1'b0, px} + PIXEL_TOLERANCE >= {1'b0, sample_x}) &&
                            ({1'b0, px} <= {1'b0, sample_x} + PIXEL_TOLERANCE);
 
    wire axes = (px == 10'd320) || (py == 10'd240);
 
    // The center column and row are drawn as axes.
    wire grid = grid_enable && (
        (px == 10'd40)  || (px == 10'd80)  || (px == 10'd120) ||
        (px == 10'd160) || (px == 10'd200) || (px == 10'd240) ||
        (px == 10'd280) || (px == 10'd360) || (px == 10'd400) ||
        (px == 10'd440) || (px == 10'd480) || (px == 10'd520) ||
        (px == 10'd560) || (px == 10'd600) ||
        (py == 10'd40)  || (py == 10'd80)  || (py == 10'd120) ||
        (py == 10'd160) || (py == 10'd200) || (py == 10'd280) ||
        (py == 10'd320) || (py == 10'd360) || (py == 10'd400) ||
        (py == 10'd440)
    );
 
    assign color = !visible ? 24'h000000 :
                   (graph_enable && (vertical_match || horizontal_match)) ? 24'hFFFFFF :
                   axes ? 24'h777777 :
                   grid ? 24'h303030 : 24'h000000;
 
endmodule
