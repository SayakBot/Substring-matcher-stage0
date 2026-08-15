--------------------------------------------------------------------------------
-- design.vhd
--
-- substring_matcher : Stage-0 SINGLE-PATTERN serial substring matcher
--
-- Mealy-style matcher:
--   match, match_start_index, match_end_index, match_id are combinational
--   functions of (a) the registered sliding window / stream position that
--   existed BEFORE this cycle, and (b) the CURRENT din / din_valid inputs.
--   They are NOT registered, so there is no extra clock of latency and no
--   possibility of a stretched multi-cycle pulse: the moment din/din_valid
--   change (at the start of the next cycle) match re-evaluates immediately.
--
-- Bit ordering convention:
--   pattern(PATTERN_LENGTH-1) = FIRST bit of the pattern (oldest bit in a
--                                matching window)
--   pattern(0)                = LAST bit of the pattern  (most recently
--                                accepted bit in a matching window)
--   shift_reg follows the same convention: on every accepted bit, the
--   window shifts left and the new bit enters at bit 0 (LSB).
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity substring_matcher is
  generic (
    PATTERN_LENGTH : integer range 1 to 16 := 8;  -- max 16 per Stage-0 spec
    INDEX_WIDTH    : integer := 8;                -- width of stream-index outputs
    ID_WIDTH       : integer := 4                 -- width of pattern-id field
  );
  port (
    clk               : in  std_logic;
    rst_n             : in  std_logic;                                  -- active-low async reset

    din               : in  std_logic;                                  -- serial input bit
    din_valid         : in  std_logic;                                  -- qualifies din

    pattern           : in  std_logic_vector(PATTERN_LENGTH-1 downto 0);
    pattern_id        : in  std_logic_vector(ID_WIDTH-1 downto 0);
    pattern_load      : in  std_logic;                                  -- load pattern/id, reset window+index

    match             : out std_logic;                                  -- 1-cycle Mealy pulse
    match_start_index : out std_logic_vector(INDEX_WIDTH-1 downto 0);
    match_end_index   : out std_logic_vector(INDEX_WIDTH-1 downto 0);
    match_id          : out std_logic_vector(ID_WIDTH-1 downto 0)
  );
end entity substring_matcher;

architecture rtl of substring_matcher is

  ------------------------------------------------------------------------
  -- FSM
  --   IDLE : no pattern loaded yet (or just reset). din_valid is ignored;
  --          the datapath does not advance. Design waits for pattern_load.
  --   RUN  : a pattern is resident in pattern_reg. Every accepted valid
  --          bit advances the sliding window and the stream index.
  --
  -- Only two states are needed: the pattern itself lives in a register
  -- (pattern_reg) and the sliding comparison window lives in the
  -- datapath (shift_reg) -- there is no need for one FSM state per
  -- pattern bit.
  ------------------------------------------------------------------------
  type state_t is (IDLE, RUN);
  signal state : state_t;

  signal shift_reg   : std_logic_vector(PATTERN_LENGTH-1 downto 0);  -- registered sliding window
  signal pattern_reg : std_logic_vector(PATTERN_LENGTH-1 downto 0);  -- registered fixed pattern
  signal id_reg      : std_logic_vector(ID_WIDTH-1 downto 0);        -- registered pattern id
  signal bit_count   : unsigned(INDEX_WIDTH-1 downto 0);             -- number of VALID bits accepted
                                                                       -- since last load/reset (0-based
                                                                       -- index of the NEXT bit to be
                                                                       -- accepted)

  -- Combinational candidate window = shift_reg shifted in with the CURRENT din.
  -- This is what makes the design Mealy: din participates in the comparison
  -- during the SAME cycle it is presented, without waiting for a register
  -- update.
  signal next_shift_reg : std_logic_vector(PATTERN_LENGTH-1 downto 0);

  signal window_full : std_logic;  -- enough bits accepted to have a full window
  signal match_comb  : std_logic;  -- combinational (Mealy) match event

begin

  ------------------------------------------------------------------------
  -- Next-window construction (combinational). Handled with a generate
  -- because a 1-bit pattern has no "upper bits" to shift.
  ------------------------------------------------------------------------
  gen_len1 : if PATTERN_LENGTH = 1 generate
    next_shift_reg <= (others => din);
  end generate gen_len1;

  gen_lenN : if PATTERN_LENGTH > 1 generate
    next_shift_reg <= shift_reg(PATTERN_LENGTH-2 downto 0) & din;
  end generate gen_lenN;

  ------------------------------------------------------------------------
  -- Window-full qualifier: at least PATTERN_LENGTH valid bits (including
  -- the one being accepted THIS cycle) have now been seen since the last
  -- load/reset. bit_count holds the index of the bit being accepted this
  -- cycle, so the window is full once bit_count >= PATTERN_LENGTH-1.
  ------------------------------------------------------------------------
  window_full <= '1' when (state = RUN) and
                           (bit_count >= to_unsigned(PATTERN_LENGTH-1, bit_count'length))
                 else '0';

  ------------------------------------------------------------------------
  -- Mealy match event.
  --   reset      > pattern_load > data processing  (priority, enforced by
  --   gating match_comb to 0 whenever pattern_load='1' - a load cycle
  --   never processes din, so it can never produce a match).
  ------------------------------------------------------------------------
  match_comb <= '1' when (pattern_load = '0') and
                          (state = RUN) and
                          (din_valid = '1') and
                          (window_full = '1') and
                          (next_shift_reg = pattern_reg)
                else '0';

  match <= match_comb;

  ------------------------------------------------------------------------
  -- Index / id outputs: zeroed when match='0' (chosen behavior, documented
  -- per spec) for unambiguous waveform inspection.
  ------------------------------------------------------------------------
  match_end_index <= std_logic_vector(bit_count) when match_comb = '1'
                      else (others => '0');

  match_start_index <= std_logic_vector(bit_count - to_unsigned(PATTERN_LENGTH-1, bit_count'length))
                        when match_comb = '1'
                        else (others => '0');

  match_id <= id_reg when match_comb = '1' else (others => '0');

  ------------------------------------------------------------------------
  -- Registered state.
  -- Priority inside the clocked process: reset > pattern_load > din_valid.
  ------------------------------------------------------------------------
  process (clk, rst_n)
  begin
    if rst_n = '0' then
      state       <= IDLE;
      shift_reg   <= (others => '0');
      pattern_reg <= (others => '0');
      id_reg      <= (others => '0');
      bit_count   <= (others => '0');

    elsif rising_edge(clk) then
      if pattern_load = '1' then
        -- Loading a new pattern always wins over data processing this cycle,
        -- and starts a fresh search: window and stream index are cleared.
        pattern_reg <= pattern;
        id_reg      <= pattern_id;
        shift_reg   <= (others => '0');
        bit_count   <= (others => '0');
        state       <= RUN;

      elsif (state = RUN) and (din_valid = '1') then
        -- Accept one valid bit: advance window and stream index by exactly one.
        shift_reg <= next_shift_reg;
        bit_count <= bit_count + 1;

      end if;
      -- din_valid = '0' (and no pattern_load): hold everything -- an invalid
      -- cycle never advances the stream position or the matching window.
    end if;
  end process;

end architecture rtl;
