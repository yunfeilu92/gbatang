// S-3511 / S-3511A GBA cartridge RTC skeleton
//
// This is a SKELETON implementation of the Seiko S-3511A RTC chip that is
// wired to GBA cartridge GPIO pins on Pokemon Ruby/Sapphire/Emerald,
// Boktai, Sennen Kazoku, etc. It implements the core command subset
// needed by Pokemon to pass the "internal battery has run dry" check and
// read date/time.
//
// Port from GBA_MiSTer rtl/gba_gpioRTCSolarGyro.vhd (VHDL) -> SystemVerilog,
// with the solar sensor and gyro paths dropped. Reduced to the RTC-only
// protocol as that's what real games use.
//
// GPIO memory map (cartridge ROM address space):
//   0x080000C4 : GPIO data    (4 bits: SIO, SCK, CS, unused)
//   0x080000C6 : GPIO dir     (4 bits: direction per pin, 1=out)
//   0x080000C8 : GPIO ctl     (bit0: 1=pins readable, 0=read as ROM)
//
// S-3511 protocol (SPI-like, 3 wires):
//   bit 0 = SCK  (clock, rising edge latches bit)
//   bit 1 = SIO  (bidirectional data)
//   bit 2 = CS   (chip select, active high)
//
//   Start sequence: SCK=1, SIO=0 while CS goes 0->1, then SCK=0, and the
//   command byte is clocked in MSB-first with CS=1. The command nibble
//   0x06 means "write this register"; 0x06 | 0x01 = 0x07 means "read".
//   Actual GBA carts send the byte reversed (LSB first) in a 0x06-prefixed
//   frame: reset=0x60, status write=0x62, status read=0x63, datetime
//   write=0x64, datetime read=0x65, time-only read=0x67.
//
// Registers:
//   Status (1 byte): bit6=24h mode (we force 1), bit7=power-lost (we clear
//   once host acknowledges by reading), others unused.
//   Date/time (7 bytes): year, month, day, dow, hour, minute, second.
//   All fields are BCD.
//
// What this skeleton does:
//   - Accepts write commands 0x60 (reset), 0x62 (store ctrl), 0x64 (store
//     datetime).
//   - Accepts read commands 0x63 (ctrl), 0x65 (datetime 7 bytes),
//     0x67 (time 3 bytes).
//   - Sources the current datetime from `rtc_time_in` (sampled once per
//     write-or-read-start), provided by top as BCD fields.
//   - Does NOT self-tick (assumes the sim harness / CPU poll updates
//     `rtc_time_in` often enough). Real HW would have an internal 1 Hz
//     osc -- leaving that as a TODO; Pokemon re-reads the RTC often so
//     latching on each read-start is plenty for boot/menu validation.
//
// What this skeleton does NOT do:
//   - Frequency register (0x68/0x69) -- returns 0
//   - Alarm registers               -- ignored
//   - Interrupt pin (INT)           -- not wired
//   - Solar sensor / gyro / rumble  -- out of scope
//
// Host-side register convention for `rtc_time_in[47:0]`:
//   [47:40] year  (BCD, 00..99, stands for 2000..2099)
//   [39:32] month (BCD, 01..12)  -- high nibble 0 always
//   [31:24] day   (BCD, 01..31)
//   [23:16] dow   (BCD, 00..06)  -- high nibble 0 always
//   [15:8]  hour  (BCD, 00..23)
//   [7:0]   minute (BCD, 00..59)
// Seconds get tied to minute[3:0] mirror for now (skeleton; real sim_main
// should pack seconds properly via an extended port if needed).
//
// TODO for a real implementation:
//   - Use a 56-bit wall clock input (add seconds field) and wire from
//     sim_main.cpp / iosys time_t.
//   - Internal 1 Hz tick so games that poll only once at boot see
//     correct advancing time.
//   - Power-lost bit: set at reset, clear when status is read or
//     status-write with bit7=0 is issued.

`default_nettype none

module gba_gpio_rtc (
    input  wire        clk,
    input  wire        resetn,

    // Wall-clock time input, BCD fields. Latched at start of each read.
    input  wire [47:0] rtc_time_in,

    // GPIO register access from CPU, one-cycle pulsed.
    // addr_sel is a 2-bit one-hot-ish decode:
    //   2'b00 -> 0xC4 (data)
    //   2'b01 -> 0xC6 (direction)
    //   2'b10 -> 0xC8 (control)
    input  wire        gpio_access,   // 1 on the cycle CPU reads or writes
    input  wire        gpio_wr,       // 1=write, 0=read
    input  wire [1:0]  gpio_addr,     // selects c4 / c6 / c8
    input  wire [3:0]  gpio_wdata,    // lower 4 bits of CPU write data
    output reg  [3:0]  gpio_rdata,    // lower 4 bits of RTC response

    // GPIO master enable (C8 bit0). Exposed so the memory controller can
    // gate the GPIO readback mux: until the game writes 1 to C8, cartridge
    // ROM reads at 0xC4/C6/C8 must return the underlying ROM data, NOT
    // GPIO pins. Non-RTC ROMs never write C8 so they see no interference.
    output wire        rtc_visible
);

    // ---- GPIO register shadows ----
    reg [3:0] gpio_dir;      // direction: 1=CPU drives, 0=RTC drives
    reg       gpio_enable;   // C8 bit0: 1 = GPIO visible to CPU, 0 = reads as ROM

    assign rtc_visible = gpio_enable;

    // Bits on the 4-pin bus, as last observed / driven.
    // Bit layout on C4 nibble:
    //   bit0 = SCK, bit1 = SIO, bit2 = CS, bit3 = unused (rumble on some carts)
    reg [3:0] pin_latched;   // last seen values (used to detect rising edges)

    // ---- Protocol state machine ----
    localparam [2:0]
        ST_IDLE    = 3'd0,  // waiting for start sequence
        ST_CMD     = 3'd1,  // clocking in 8-bit command, MSB first
        ST_RD_DATA = 3'd2,  // transmitting N bytes out (MSB first per byte, LSB byte first)
        ST_WR_DATA = 3'd3;  // receiving N bytes in

    reg [2:0] state;
    reg [7:0] command;
    reg [2:0] byte_len;    // how many bytes this transaction transfers
    reg [5:0] bit_cnt;     // bit index within the whole transfer (0..55 max, 7 bytes * 8)
    reg [7:0] buffer [0:6];// up to 7 bytes of date/time data

    // Output SIO bit while RTC is driving it.
    reg       sio_out;

    // ---- S-3511 register content ----
    // Status (aka CTL in MiSTer)
    //   bit6 = 24h/12h (we always present 24h -> 1)
    //   bit7 = power-lost (set after power-on until host reads status)
    reg [7:0] status_reg;

    // Date/time latched from rtc_time_in at start of a read command,
    // expressed in the on-wire order the S-3511 uses.
    reg [7:0] dt_year, dt_month, dt_day, dt_dow, dt_hour, dt_min, dt_sec;

    // ---- Helpers ----
    // Detect C4 pin write: CPU writes GPIO data. The pins the CPU
    // controls are indicated by `gpio_dir`; we only sample those as
    // incoming signals. Pins CPU doesn't drive keep their latched
    // value, or are driven by us (sio_out) if we own SIO.
    wire [3:0] new_pins;
    assign new_pins = (gpio_wdata & gpio_dir) | (pin_latched & ~gpio_dir);

    wire sck_rising;
    assign sck_rising = (~pin_latched[0]) & new_pins[0];

    wire cs_now;
    assign cs_now = new_pins[2];

    // ---- Read-out response on C4 ----
    // When the bus owner (per gpio_dir) is the RTC for SIO, we drive
    // sio_out. Otherwise the CPU's last-written value reads back.
    // SCK and CS always read back as last-written (they are CPU->RTC).
    function [3:0] gpio_c4_readback;
        input [3:0] pins;
        input       sio_drive;
        input       sio_bit;
        begin
            gpio_c4_readback = pins;
            if (sio_drive) gpio_c4_readback[1] = sio_bit;
        end
    endfunction

    wire sio_drive_by_rtc;
    // RTC drives SIO when direction bit1 = 0 (CPU wants to read)
    assign sio_drive_by_rtc = ~gpio_dir[1];

    // ---- Reset / main proc ----
    integer i;
    always @(posedge clk) begin
        if (!resetn) begin
            gpio_dir      <= 4'h0;
            gpio_enable   <= 1'b0;
            pin_latched   <= 4'h0;
            state         <= ST_IDLE;
            command       <= 8'h0;
            byte_len      <= 3'd0;
            bit_cnt       <= 6'd0;
            sio_out       <= 1'b0;
            status_reg    <= 8'h40;  // 24h mode on, power-lost not yet
            dt_year       <= 8'h00;
            dt_month      <= 8'h01;
            dt_day        <= 8'h01;
            dt_dow        <= 8'h00;
            dt_hour       <= 8'h00;
            dt_min        <= 8'h00;
            dt_sec        <= 8'h00;
            for (i = 0; i < 7; i = i + 1) buffer[i] <= 8'h00;
            gpio_rdata    <= 4'h0;
        end else begin
            // Default read response: latched pins (GPIO-visible only)
            if (gpio_access && !gpio_wr) begin
                case (gpio_addr)
                    2'b00: gpio_rdata <= gpio_enable
                                         ? gpio_c4_readback(pin_latched,
                                                            sio_drive_by_rtc,
                                                            sio_out)
                                         : 4'h0;
                    2'b01: gpio_rdata <= gpio_dir;
                    2'b10: gpio_rdata <= {3'b000, gpio_enable};
                    default: gpio_rdata <= 4'h0;
                endcase
            end

            // Writes
            if (gpio_access && gpio_wr) begin
                case (gpio_addr)
                    2'b01: gpio_dir    <= gpio_wdata;       // C6: direction
                    2'b10: gpio_enable <= gpio_wdata[0];    // C8: master enable
                    2'b00: begin                            // C4: data
                        // Advance protocol based on rising SCK / CS edges.
                        // Always update latched pin values at the end.

                        // CS fell -> transaction abort back to IDLE
                        if (pin_latched[2] && !cs_now) begin
                            state   <= ST_IDLE;
                            bit_cnt <= 6'd0;
                        end

                        // CS rising while SCK=1: start of new frame
                        if (!pin_latched[2] && cs_now && new_pins[0]) begin
                            state   <= ST_CMD;
                            bit_cnt <= 6'd0;
                            command <= 8'h0;
                        end

                        // SCK rising, CS high: clock a bit
                        if (sck_rising && cs_now) begin
                            case (state)
                                ST_CMD: begin
                                    // GBA carts send command LSB-first. Shift in.
                                    command <= {new_pins[1], command[7:1]};
                                    bit_cnt <= bit_cnt + 6'd1;
                                    if (bit_cnt == 6'd7) begin
                                        // Decide what to do with this command.
                                        // Sample wall clock so reads are consistent.
                                        dt_year  <= rtc_time_in[47:40];
                                        dt_month <= rtc_time_in[39:32];
                                        dt_day   <= rtc_time_in[31:24];
                                        dt_dow   <= rtc_time_in[23:16];
                                        dt_hour  <= rtc_time_in[15:8];
                                        dt_min   <= rtc_time_in[7:0];
                                        dt_sec   <= 8'h00;  // TODO: extend rtc_time_in

                                        bit_cnt <= 6'd0;
                                        // New command is in `command` shifted with
                                        // the latest bit; decode the committed value:
                                        case ({new_pins[1], command[7:1]})
                                            8'h60: begin  // reset
                                                state      <= ST_IDLE;
                                                status_reg <= 8'h40;
                                            end
                                            8'h62: begin  // write status
                                                state    <= ST_WR_DATA;
                                                byte_len <= 3'd1;
                                            end
                                            8'h63: begin  // read status
                                                state     <= ST_RD_DATA;
                                                byte_len  <= 3'd1;
                                                buffer[0] <= status_reg;
                                                // Clear power-lost after host reads
                                                status_reg[7] <= 1'b0;
                                            end
                                            8'h64: begin  // write datetime (7 B)
                                                state    <= ST_WR_DATA;
                                                byte_len <= 3'd7;
                                            end
                                            8'h65: begin  // read datetime (7 B)
                                                state     <= ST_RD_DATA;
                                                byte_len  <= 3'd7;
                                                buffer[0] <= rtc_time_in[47:40]; // year
                                                buffer[1] <= rtc_time_in[39:32]; // month
                                                buffer[2] <= rtc_time_in[31:24]; // day
                                                buffer[3] <= rtc_time_in[23:16]; // dow
                                                buffer[4] <= rtc_time_in[15:8];  // hour
                                                buffer[5] <= rtc_time_in[7:0];   // minute
                                                buffer[6] <= 8'h00;              // second (stub)
                                            end
                                            8'h67: begin  // read time only (3 B)
                                                state     <= ST_RD_DATA;
                                                byte_len  <= 3'd3;
                                                buffer[0] <= rtc_time_in[15:8];  // hour
                                                buffer[1] <= rtc_time_in[7:0];   // minute
                                                buffer[2] <= 8'h00;              // second (stub)
                                            end
                                            default: state <= ST_IDLE;
                                        endcase
                                    end
                                end
                                ST_RD_DATA: begin
                                    // Present MSB of current byte on SIO
                                    // On GBA the S-3511 sends LSB first per byte,
                                    // LSByte first.
                                    sio_out <= buffer[bit_cnt[5:3]][bit_cnt[2:0]];
                                    bit_cnt <= bit_cnt + 6'd1;
                                    if (bit_cnt == {byte_len, 3'b111}) begin
                                        // last bit of last byte
                                        state   <= ST_IDLE;
                                        bit_cnt <= 6'd0;
                                    end
                                end
                                ST_WR_DATA: begin
                                    // Shift bit into current byte (LSB first)
                                    buffer[bit_cnt[5:3]] <=
                                        {new_pins[1],
                                         buffer[bit_cnt[5:3]][7:1]};
                                    bit_cnt <= bit_cnt + 6'd1;
                                    if (bit_cnt == {byte_len, 3'b111}) begin
                                        // End of frame. For ST_WR_DATA we
                                        // commit status or datetime to our
                                        // internal regs. Skeleton: commit to
                                        // status only (datetime is sourced
                                        // from the wall clock anyway).
                                        if (command == 8'h62)
                                            status_reg <= buffer[0];
                                        state   <= ST_IDLE;
                                        bit_cnt <= 6'd0;
                                    end
                                end
                                default: ;
                            endcase
                        end

                        pin_latched <= new_pins;
                    end
                    default: ;
                endcase
            end
        end
    end

endmodule

`default_nettype wire
