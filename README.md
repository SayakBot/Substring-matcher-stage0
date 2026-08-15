# Single-Pattern Serial Substring Matcher (Stage 0)

A synthesizable VHDL-2008 finite-state-machine core that finds every
occurrence — including overlapping ones — of a single fixed bit pattern in
a serially-streamed bit sequence, and reports each match as a one-clock-cycle
pulse together with its start index, end index, and pattern ID.

This is **Stage 0** of a larger multi-pattern FPGA substring-search project.
It intentionally implements *only* the single-pattern matching kernel — no
pattern RAM, no multi-pattern architecture, no Aho-Corasick/hashing, no
150-kbit buffering. Those are out of scope for this stage.

---

## 1. Files

| File | Purpose |
|---|---|
| `design.vhd` | `substring_matcher` entity/architecture (the DUT) |
| `testbench.vhd` | Self-checking testbench with an independent reference model |

---

## 2. Interface

```vhdl
entity substring_matcher is
  generic (
    PATTERN_LENGTH : integer range 1 to 16 := 8;
    INDEX_WIDTH    : integer := 8;
    ID_WIDTH       : integer := 4
  );
  port (
    clk               : in  std_logic;
    rst_n             : in  std_logic;                 -- active-low

    din               : in  std_logic;
    din_valid         : in  std_logic;

    pattern           : in  std_logic_vector(PATTERN_LENGTH-1 downto 0);
    pattern_id        : in  std_logic_vector(ID_WIDTH-1 downto 0);
    pattern_load      : in  std_logic;

    match             : out std_logic;                 -- 1-cycle Mealy pulse
    match_start_index : out std_logic_vector(INDEX_WIDTH-1 downto 0);
    match_end_index   : out std_logic_vector(INDEX_WIDTH-1 downto 0);
    match_id          : out std_logic_vector(ID_WIDTH-1 downto 0)
  );
end entity substring_matcher;
```

**Bit-ordering convention:** `pattern(PATTERN_LENGTH-1)` is the pattern's
*first* bit (oldest bit in a matching window); `pattern(0)` is its *last*
bit (most recently accepted bit). `shift_reg` follows the same convention:
on every accepted bit the window shifts left and the new bit enters at
bit 0 (LSB).

---

## 3. FSM and Mealy classification

Two states are used:

- **IDLE** — no pattern loaded yet (or just reset). `din_valid` is ignored;
  the datapath does not advance.
- **RUN** — a pattern is resident in `pattern_reg`. Every accepted valid
  bit advances the sliding window (`shift_reg`) and the stream-position
  counter (`bit_count`) by exactly one.

No per-pattern-bit states are used — the pattern lives in a register and
the sliding comparison window is handled entirely by the datapath.

**This is a Mealy machine.** `match`, `match_start_index`,
`match_end_index`, and `match_id` are combinational functions of
*registered state* (`shift_reg`, `bit_count` — left over from prior
cycles) **and** the *current-cycle inputs* (`din`, `din_valid`), evaluated
in the same cycle those inputs are presented. Concretely:

```vhdl
next_shift_reg <= shift_reg(PATTERN_LENGTH-2 downto 0) & din;   -- includes CURRENT din
match_comb <= '1' when pattern_load='0' and state=RUN and din_valid='1'
                   and window_full='1' and next_shift_reg = pattern_reg
              else '0';
match <= match_comb;   -- never registered
```

Nothing about `match` waits for a clock edge to reflect `din` — that is the
defining Mealy property, and it is exactly what makes a same-cycle,
non-latent, non-stretched pulse possible.

---

## 4. Timing: exactly when `match` goes high

At the start of cycle *N*, `shift_reg` holds the window built from bits
`0..N-1` (registered at the previous edge). `din` for cycle *N* is applied
combinationally; `next_shift_reg` becomes the window through bit *N*. If it
equals `pattern_reg` (and the window is full, `din_valid='1'`,
`pattern_load='0'`), `match='1'` for the **entirety of cycle N** — the same
transaction that accepts the final pattern bit.

At the next rising edge, `shift_reg` registers `next_shift_reg`, `din`
changes for cycle *N*+1, and `match_comb` is re-evaluated from scratch. It
returns to `'0'` unless cycle *N*+1 **independently** completes another
match. There is no MATCH state and no flip-flop that holds `match` high —
it cannot stretch.

Worked examples (also encoded as testbench scenarios):

```
pattern = "101"      pattern = "11"       pattern = "101"
stream  = "10101"    stream  = "111"      stream  = "1011"
match   = "00101"    match   = "011"      match   = "0010"
(two independent      (two independent     (must NOT read "0011" --
 overlapping matches)  overlapping matches)  no stretched pulse)
```

---

## 5. Start / end index calculation

`bit_count` is a zero-based counter of **valid** bits accepted since the
last `pattern_load`/reset. Its value going into cycle *N* is the index of
the bit being accepted in cycle *N*:

```
match_end_index   = bit_count
match_start_index = bit_count - (PATTERN_LENGTH - 1)
```

`din_valid='0'` cycles never touch `bit_count`, so gaps in the stream
never shift the index or the matching window.

---

## 6. Overlapping matches

Because the window slides one bit at a time and is fully re-compared every
cycle, an occurrence ending at index *N* and another ending at *N*+1 are
detected independently — nothing suppresses re-matching just because the
previous cycle also matched. This is why `"101"` inside `"10101"` fires at
both cycle 2 and cycle 4.

---

## 7. One-clock-cycle pulse guarantee

`match` is `match_comb` — purely combinational off `shift_reg`,
`bit_count`, `din`, `din_valid`, and `pattern_load`. It is **never
registered**. The instant the next cycle's inputs change, `match_comb` is
recomputed from those new values and can only be `'1'` again if that new
cycle independently satisfies every match condition.

---

## 8. Reset and load priority

Active-low async reset (`rst_n`). After reset: FSM → `IDLE`, `shift_reg`,
`pattern_reg`, `id_reg`, `bit_count` all cleared, `match = '0'`.

Priority inside the clocked process, and reflected in `match_comb`'s
gating, is:

```
reset  >  pattern_load  >  data processing (din_valid)
```

A `pattern_load` cycle always clears `shift_reg`/`bit_count` and starts a
fresh search; it can never itself produce a match (`match_comb` is gated
by `pattern_load='0'`), and any `din_valid` presented that same cycle is
ignored.

Outputs when `match='0'`: `match_start_index`, `match_end_index`, and
`match_id` are **zeroed** (chosen behavior, for unambiguous waveform
inspection) rather than holding their previous values.

---

## 9. Verification

`testbench.vhd` instantiates **two** DUTs — `PATTERN_LENGTH=8` and
`PATTERN_LENGTH=16` — to cover both required pattern widths, each driven
by its own self-checking stimulus process.

**Reference model:** independent of the DUT's shift-register algorithm. It
keeps a flat history buffer of every accepted valid bit (indexed by a
local "since last load/reset" position) and, on every accepted bit,
performs an explicit element-by-element comparison loop against the last
`PATTERN_LENGTH` history entries — a different computational structure
than the DUT's rolling shift register, reaching the same result
independently. Every single cycle in every scenario — match, no-match,
and invalid-gap alike — is checked against it, including
`match_start_index`, `match_end_index`, and `match_id`.

**Coverage (120 labeled scenarios total, 60 per DUT width):**

| # | Requirement | Scenario |
|---|---|---|
| 1 | Pattern at start of stream | ✅ |
| 2 | Pattern at end of stream | ✅ |
| 3 | Pattern in the middle | ✅ |
| 4 | No match | ✅ (dense near-miss stream) |
| 5 | Exactly one match | ✅ |
| 6 | Multiple matches | ✅ |
| 7 | Overlapping matches | ✅ (alternating pattern) |
| 8 | Consecutive matches | ✅ (all-ones pattern, match every cycle) |
| 9 | All-zero pattern | ✅ |
| 10 | All-one pattern | ✅ |
| 11 | Alternating pattern | ✅ |
| 12 | Pattern longer than stream | ✅ (window never fills) |
| 13 | Invalid `din_valid` gaps | ✅ |
| 14 | Multiple pattern loads | ✅ |
| 15 | Reset mid-stream | ✅ |
| 16 | Pattern ID verification | ✅ |
| 17 | Start-index verification | ✅ (deep in a long stream) |
| 18 | End-index verification | ✅ |
| 19–21 | Random patterns / streams / gaps | ✅ (40 randomized scenarios per DUT) |
| 22 | Boundary: earliest possible match | ✅ |
| 23 | Boundary: final possible match | ✅ |
| 24 | No stretched pulse across genuinely independent vs. spurious matches | ✅ (checked every single cycle, all scenarios) |

At the end of simulation the testbench prints a pass/fail summary with
total scenario and error counts for each DUT width.

---

## 10. Simulator / commands (GHDL 5.1.1)

```bash
ghdl -i --std=08 design.vhd testbench.vhd
ghdl -m  --std=08 tb_substring_matcher
ghdl -r  --std=08 tb_substring_matcher --vcd=dump.vcd
```

The testbench has no `std.env` dependency (portable to plain VHDL-93
elaboration too if needed) — its clock generator self-stops once both
DUTs finish testing, so the simulation terminates cleanly on its own.

Open `dump.vcd` in EDA Playground's EPWave (or GTKWave). GHDL's `--vcd`
dumps the full design hierarchy, so DUT-internal signals
(`shift_reg`, `pattern_reg`, `bit_count`, `state`, etc., inside both `uut8`
and `uut16`) are already present in the waveform.

**Expected waveform behavior:**
- During a `pattern_load` cycle: `match='0'` unconditionally.
- On a matching final bit: `match` pulses high for exactly one cycle;
  index/ID outputs are valid only during that cycle, `0` otherwise.
- `din_valid='0'` cycles: `shift_reg`, `bit_count`, `match` all frozen/`0`.
- All-ones pattern vs. all-ones stream: `match` pulses on *every* cycle
  once the window fills — a dense but always discrete pulse train, never
  a solid high level.

---

## 11. Scope note

This repository deliberately covers **only** the single-pattern matching
kernel described above. It does not include (and is not meant to include)
multi-pattern storage, a pattern RAM, 150-kbit main-string buffering,
Aho-Corasick, hashing, a result RAM, or any vendor-specific IP — those
belong to later stages of the larger project.
