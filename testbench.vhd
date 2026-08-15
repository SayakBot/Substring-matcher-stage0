--------------------------------------------------------------------------------
-- testbench.vhd
--
-- Self-checking testbench for substring_matcher.
--
-- Two DUT instances are exercised concurrently:
--   uut8  : PATTERN_LENGTH = 8
--   uut16 : PATTERN_LENGTH = 16
-- (both required by Stage-0 spec item 4).
--
-- REFERENCE MODEL: implemented independently of the DUT's shift-register
-- algorithm. It keeps a flat history buffer of every ACCEPTED valid bit
-- (indexed by a local "since last load/reset" position), and on every
-- accepted bit performs an explicit element-by-element comparison loop
-- against the last PATTERN_LENGTH entries of that history. This is a
-- different computational structure than the DUT's rolling shift register
-- (no rolling window register, no incremental compare) even though it must
-- of course reach the same mathematical conclusion.
--
-- Every single accepted/invalid cycle in every scenario is checked against
-- the reference model, including the single most important property of
-- this design: that match is a true one-cycle Mealy pulse that never
-- stretches across a non-matching cycle.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

entity tb_substring_matcher is
end entity tb_substring_matcher;

architecture sim of tb_substring_matcher is

  constant CLK_PERIOD : time := 10 ns;
  signal clk : std_logic := '0';
  signal sim_running : boolean := true;  -- cleared once both DUTs finish testing

  constant IDXW : integer := 16;  -- INDEX_WIDTH used for both DUTs
  constant IDW  : integer := 8;   -- ID_WIDTH used for both DUTs

  ------------------------------------------------------------------
  -- DUT8 (PATTERN_LENGTH = 8)
  ------------------------------------------------------------------
  constant PLEN8 : integer := 8;

  signal rst_n8        : std_logic := '0';
  signal din8          : std_logic := '0';
  signal din_valid8    : std_logic := '0';
  signal pattern8      : std_logic_vector(PLEN8-1 downto 0) := (others => '0');
  signal pattern_id8   : std_logic_vector(IDW-1 downto 0)   := (others => '0');
  signal pattern_load8 : std_logic := '0';
  signal match8        : std_logic;
  signal match_start8  : std_logic_vector(IDXW-1 downto 0);
  signal match_end8    : std_logic_vector(IDXW-1 downto 0);
  signal match_id8     : std_logic_vector(IDW-1 downto 0);

  ------------------------------------------------------------------
  -- DUT16 (PATTERN_LENGTH = 16)
  ------------------------------------------------------------------
  constant PLEN16 : integer := 16;

  signal rst_n16        : std_logic := '0';
  signal din16          : std_logic := '0';
  signal din_valid16    : std_logic := '0';
  signal pattern16      : std_logic_vector(PLEN16-1 downto 0) := (others => '0');
  signal pattern_id16   : std_logic_vector(IDW-1 downto 0)    := (others => '0');
  signal pattern_load16 : std_logic := '0';
  signal match16        : std_logic;
  signal match_start16  : std_logic_vector(IDXW-1 downto 0);
  signal match_end16    : std_logic_vector(IDXW-1 downto 0);
  signal match_id16     : std_logic_vector(IDW-1 downto 0);

  signal done8, done16               : boolean := false;
  signal err_count8,  err_count16    : integer := 0;
  signal scenario_count8, scenario_count16 : integer := 0;

begin

  ------------------------------------------------------------------
  -- Clock. Free-running while sim_running='true'; once it is cleared,
  -- this concurrent assignment stops scheduling further toggle events
  -- (RHS becomes "clk <= clk", i.e. no change, no new event), which lets
  -- GHDL end the simulation naturally with no std.env dependency.
  ------------------------------------------------------------------
  clk <= not clk after CLK_PERIOD / 2 when sim_running else clk;

  ------------------------------------------------------------------
  -- DUT instances
  ------------------------------------------------------------------
  uut8 : entity work.substring_matcher
    generic map (
      PATTERN_LENGTH => PLEN8,
      INDEX_WIDTH    => IDXW,
      ID_WIDTH       => IDW
    )
    port map (
      clk               => clk,
      rst_n             => rst_n8,
      din               => din8,
      din_valid         => din_valid8,
      pattern           => pattern8,
      pattern_id        => pattern_id8,
      pattern_load      => pattern_load8,
      match             => match8,
      match_start_index => match_start8,
      match_end_index   => match_end8,
      match_id          => match_id8
    );

  uut16 : entity work.substring_matcher
    generic map (
      PATTERN_LENGTH => PLEN16,
      INDEX_WIDTH    => IDXW,
      ID_WIDTH       => IDW
    )
    port map (
      clk               => clk,
      rst_n             => rst_n16,
      din               => din16,
      din_valid         => din_valid16,
      pattern           => pattern16,
      pattern_id        => pattern_id16,
      pattern_load      => pattern_load16,
      match             => match16,
      match_start_index => match_start16,
      match_end_index   => match_end16,
      match_id          => match_id16
    );

  ------------------------------------------------------------------
  -- Stimulus + independent reference model : DUT8 (PATTERN_LENGTH=8)
  ------------------------------------------------------------------
  stim8 : process
    type hist_array_t is array (0 to 255) of std_logic;
    variable hist       : hist_array_t;
    variable hist_count : integer := 0;
    variable ref_pat    : std_logic_vector(PLEN8-1 downto 0) := (others => '0');
    variable ref_id     : std_logic_vector(IDW-1 downto 0)   := (others => '0');

    variable seed1 : positive := 17;
    variable seed2 : positive := 89;
    variable rnd    : real;
    variable local_idx : integer;
    variable exp_match  : boolean;

    ----------------------------------------------------------------
    procedure check_error(cond : boolean; msg : string) is
    begin
      if not cond then
        report "DUT8 MISMATCH: " & msg severity error;
        err_count8 <= err_count8 + 1;
      end if;
    end procedure;

    ----------------------------------------------------------------
    -- Drive one clock cycle.
    --   mode = 'L' : pattern_load cycle (load_pat/load_id applied)
    --   mode = 'B' : normal bit cycle (bit_val/valid_f applied)
    -- Stimulus is applied right after a rising edge, sampled at
    -- mid-cycle (combinational Mealy outputs are stable there), then
    -- the closing rising edge is consumed (this is the edge at which
    -- the DUT registers the effect of this cycle).
    ----------------------------------------------------------------
    procedure do_cycle(mode     : character;
                        bit_val  : std_logic;
                        valid_f  : std_logic;
                        load_pat : std_logic_vector(PLEN8-1 downto 0) := (others => '0');
                        load_id  : std_logic_vector(IDW-1 downto 0)   := (others => '0')) is
    begin
      if mode = 'L' then
        pattern8      <= load_pat;
        pattern_id8   <= load_id;
        pattern_load8 <= '1';
        din_valid8    <= '0';
        din8          <= '0';
      else
        pattern_load8 <= '0';
        din8          <= bit_val;
        din_valid8    <= valid_f;
      end if;

      wait for CLK_PERIOD / 2;  -- mid-cycle: combinational outputs settled

      if mode = 'L' then
        check_error(match8 = '0', "match asserted during a pattern_load cycle");
      else
        if valid_f = '1' then
          hist(hist_count) := bit_val;
          local_idx := hist_count;
          hist_count := hist_count + 1;

          if local_idx >= PLEN8 - 1 then
            exp_match := true;
            for k in 0 to PLEN8 - 1 loop
              if hist(local_idx - (PLEN8 - 1) + k) /= ref_pat(PLEN8 - 1 - k) then
                exp_match := false;
              end if;
            end loop;
          else
            exp_match := false;
          end if;
        else
          exp_match := false;  -- an invalid cycle can never complete a match
        end if;

        if exp_match then
          check_error(match8 = '1', "expected match=1, got 0 (missed match)");
          check_error(unsigned(match_end8) = to_unsigned(local_idx, IDXW),
                      "wrong match_end_index");
          check_error(unsigned(match_start8) = to_unsigned(local_idx - (PLEN8 - 1), IDXW),
                      "wrong match_start_index");
          check_error(match_id8 = ref_id, "wrong match_id");
        else
          check_error(match8 = '0', "expected match=0, got 1 (spurious or stretched pulse)");
        end if;
      end if;

      wait until rising_edge(clk);  -- DUT registers this cycle's effect here

      if mode = 'L' then
        pattern_load8 <= '0';
        hist_count := 0;
        ref_pat := load_pat;
        ref_id  := load_id;
      end if;
    end procedure;

    ----------------------------------------------------------------
    procedure load_pattern(pat : std_logic_vector(PLEN8-1 downto 0);
                            pid : std_logic_vector(IDW-1 downto 0)) is
    begin
      do_cycle('L', '0', '0', pat, pid);
    end procedure;

    ----------------------------------------------------------------
    -- Feed a stream described by a string of '0'/'1' (valid bits) and
    -- 'g' (invalid gap cycle: din_valid=0, must not advance anything).
    ----------------------------------------------------------------
    procedure run_stream(s : string) is
      variable bv : std_logic;
      variable vf : std_logic;
    begin
      for i in s'range loop
        if s(i) = 'g' then
          bv := '0'; vf := '0';
        elsif s(i) = '1' then
          bv := '1'; vf := '1';
        else
          bv := '0'; vf := '1';
        end if;
        do_cycle('B', bv, vf);
      end loop;
      scenario_count8 <= scenario_count8 + 1;
    end procedure;

    ----------------------------------------------------------------
    procedure do_reset is
    begin
      rst_n8        <= '0';
      din8          <= '0';
      din_valid8    <= '0';
      pattern_load8 <= '0';
      wait for CLK_PERIOD * 2;
      wait until rising_edge(clk);
      rst_n8 <= '1';
      hist_count := 0;
      ref_pat := (others => '0');
      ref_id  := (others => '0');
      wait until rising_edge(clk);
    end procedure;

    ----------------------------------------------------------------
    procedure random_scenario is
      variable pat  : std_logic_vector(PLEN8-1 downto 0);
      variable pid  : std_logic_vector(IDW-1 downto 0);
      variable slen : integer;
      variable s    : string(1 to 80);
      variable r    : real;
    begin
      for i in pat'range loop
        uniform(seed1, seed2, r);
        if r < 0.5 then pat(i) := '0'; else pat(i) := '1'; end if;
      end loop;
      uniform(seed1, seed2, r);
      pid := std_logic_vector(to_unsigned(integer(r * 255.0), IDW));

      load_pattern(pat, pid);

      uniform(seed1, seed2, r);
      slen := 20 + integer(r * 40.0);  -- 20..60 cycles
      for i in 1 to slen loop
        uniform(seed1, seed2, r);
        if r < 0.15 then
          s(i) := 'g';
        elsif r < 0.575 then
          s(i) := '0';
        else
          s(i) := '1';
        end if;
      end loop;
      run_stream(s(1 to slen));
    end procedure;

  begin
    do_reset;

    -- Item 1: pattern at the very beginning of the stream
    load_pattern("10110010", x"01");
    run_stream("10110010");

    -- Item 2: pattern at the end of the stream
    load_pattern("10110010", x"02");
    run_stream("00000000" & "10110010");

    -- Item 3: pattern in the middle of the stream
    load_pattern("10110010", x"03");
    run_stream("000" & "10110010" & "111");

    -- Item 4: no match anywhere (stream full of near-misses of the pattern)
    load_pattern("10110010", x"04");
    run_stream("10110011" & "10110011");

    -- Item 5: exactly one match
    load_pattern("10110010", x"05");
    run_stream("11" & "10110010" & "00");

    -- Item 6: multiple, non-overlapping matches
    load_pattern("10110010", x"06");
    run_stream("10110010" & "000" & "10110010" & "111" & "10110010");

    -- Items 7 & 11: overlapping matches with an alternating pattern
    load_pattern("01010101", x"07");
    run_stream("0101010101010101010101");

    -- Items 8, 10 & 24: genuinely consecutive independent matches every
    -- cycle (all-ones pattern) -- the critical stretched-pulse stress test
    load_pattern("11111111", x"08");
    run_stream("111111111111111");

    -- Item 9: all-zero pattern
    load_pattern("00000000", x"09");
    run_stream("0000" & "00000000" & "0000");

    -- Item 12: pattern longer than the available stream (window never fills)
    load_pattern("10110010", x"0A");
    run_stream("1011");

    -- Item 13: invalid din_valid gaps interleaved inside a matching stream.
    -- Discarding the 'g' cycles, the valid-bit sequence is exactly
    -- "10110010" -- a match must still be found.
    load_pattern("10110010", x"0B");
    run_stream("1g0g1g1g0g0g1g0");

    -- Item 14: multiple pattern loads in sequence, no reset in between
    load_pattern("10110010", x"0C");
    run_stream("00" & "10110010");
    load_pattern("11001100", x"0D");
    run_stream("11001100" & "11");
    load_pattern("11110000", x"0E");
    run_stream("00" & "11110000" & "00");

    -- Item 15: reset applied mid-stream, then resume with a fresh load
    load_pattern("10110010", x"0F");
    do_cycle('B', '1', '1');
    do_cycle('B', '0', '1');
    do_cycle('B', '1', '1');
    scenario_count8 <= scenario_count8 + 1;
    do_reset;
    load_pattern("10110010", x"10");
    run_stream("10110010");

    -- Item 16: pattern-ID verification across distinct loaded patterns
    load_pattern("11000011", x"5A");
    run_stream("11000011");
    load_pattern("00111100", x"A5");
    run_stream("00111100");

    -- Items 17/18: start/end index correctness deep into a long stream
    load_pattern("10110010", x"11");
    run_stream("0110100101110010101101101" & "10110010" & "0110");

    -- Item 22: boundary -- earliest possible match, at the very first
    -- opportunity (cycle index PATTERN_LENGTH-1), no leading junk at all
    load_pattern("10110010", x"12");
    run_stream("10110010");

    -- Item 23: boundary -- match completes on the very last bit simulated
    load_pattern("10110010", x"13");
    run_stream("0101101001011010" & "10110010");

    -- Extra: dense mix of gaps + overlaps + repeats in one long stream
    load_pattern("01010101", x"14");
    run_stream("g0101010101g0101010g10101g0101010101010g1");

    -- Extra: non-uniform pattern, further stretched-pulse stress
    load_pattern("10101011", x"15");
    run_stream("101010111010101101010111110101011");

    -- Extra: match immediately following a fresh load (start index resets
    -- to 0 for the new load even though many bits were processed before it)
    load_pattern("11100011", x"16");
    run_stream("000000000000000000");
    load_pattern("10011001", x"17");
    run_stream("10011001000");

    -- Item 19/20/21: randomized patterns, streams and invalid gaps
    for r_iter in 1 to 40 loop
      random_scenario;
    end loop;

    report "DUT8  scenarios=" & integer'image(scenario_count8) &
           " errors=" & integer'image(err_count8);

    done8 <= true;
    wait;
  end process stim8;

  ------------------------------------------------------------------
  -- Stimulus + independent reference model : DUT16 (PATTERN_LENGTH=16)
  ------------------------------------------------------------------
  stim16 : process
    type hist_array_t is array (0 to 255) of std_logic;
    variable hist       : hist_array_t;
    variable hist_count : integer := 0;
    variable ref_pat    : std_logic_vector(PLEN16-1 downto 0) := (others => '0');
    variable ref_id     : std_logic_vector(IDW-1 downto 0)    := (others => '0');

    variable seed1 : positive := 233;
    variable seed2 : positive := 577;
    variable rnd    : real;
    variable local_idx : integer;
    variable exp_match  : boolean;

    ----------------------------------------------------------------
    procedure check_error(cond : boolean; msg : string) is
    begin
      if not cond then
        report "DUT16 MISMATCH: " & msg severity error;
        err_count16 <= err_count16 + 1;
      end if;
    end procedure;

    ----------------------------------------------------------------
    procedure do_cycle(mode     : character;
                        bit_val  : std_logic;
                        valid_f  : std_logic;
                        load_pat : std_logic_vector(PLEN16-1 downto 0) := (others => '0');
                        load_id  : std_logic_vector(IDW-1 downto 0)    := (others => '0')) is
    begin
      if mode = 'L' then
        pattern16      <= load_pat;
        pattern_id16   <= load_id;
        pattern_load16 <= '1';
        din_valid16    <= '0';
        din16          <= '0';
      else
        pattern_load16 <= '0';
        din16          <= bit_val;
        din_valid16    <= valid_f;
      end if;

      wait for CLK_PERIOD / 2;

      if mode = 'L' then
        check_error(match16 = '0', "match asserted during a pattern_load cycle");
      else
        if valid_f = '1' then
          hist(hist_count) := bit_val;
          local_idx := hist_count;
          hist_count := hist_count + 1;

          if local_idx >= PLEN16 - 1 then
            exp_match := true;
            for k in 0 to PLEN16 - 1 loop
              if hist(local_idx - (PLEN16 - 1) + k) /= ref_pat(PLEN16 - 1 - k) then
                exp_match := false;
              end if;
            end loop;
          else
            exp_match := false;
          end if;
        else
          exp_match := false;
        end if;

        if exp_match then
          check_error(match16 = '1', "expected match=1, got 0 (missed match)");
          check_error(unsigned(match_end16) = to_unsigned(local_idx, IDXW),
                      "wrong match_end_index");
          check_error(unsigned(match_start16) = to_unsigned(local_idx - (PLEN16 - 1), IDXW),
                      "wrong match_start_index");
          check_error(match_id16 = ref_id, "wrong match_id");
        else
          check_error(match16 = '0', "expected match=0, got 1 (spurious or stretched pulse)");
        end if;
      end if;

      wait until rising_edge(clk);

      if mode = 'L' then
        pattern_load16 <= '0';
        hist_count := 0;
        ref_pat := load_pat;
        ref_id  := load_id;
      end if;
    end procedure;

    ----------------------------------------------------------------
    procedure load_pattern(pat : std_logic_vector(PLEN16-1 downto 0);
                            pid : std_logic_vector(IDW-1 downto 0)) is
    begin
      do_cycle('L', '0', '0', pat, pid);
    end procedure;

    ----------------------------------------------------------------
    procedure run_stream(s : string) is
      variable bv : std_logic;
      variable vf : std_logic;
    begin
      for i in s'range loop
        if s(i) = 'g' then
          bv := '0'; vf := '0';
        elsif s(i) = '1' then
          bv := '1'; vf := '1';
        else
          bv := '0'; vf := '1';
        end if;
        do_cycle('B', bv, vf);
      end loop;
      scenario_count16 <= scenario_count16 + 1;
    end procedure;

    ----------------------------------------------------------------
    procedure do_reset is
    begin
      rst_n16        <= '0';
      din16          <= '0';
      din_valid16    <= '0';
      pattern_load16 <= '0';
      wait for CLK_PERIOD * 2;
      wait until rising_edge(clk);
      rst_n16 <= '1';
      hist_count := 0;
      ref_pat := (others => '0');
      ref_id  := (others => '0');
      wait until rising_edge(clk);
    end procedure;

    ----------------------------------------------------------------
    procedure random_scenario is
      variable pat  : std_logic_vector(PLEN16-1 downto 0);
      variable pid  : std_logic_vector(IDW-1 downto 0);
      variable slen : integer;
      variable s    : string(1 to 100);
      variable r    : real;
    begin
      for i in pat'range loop
        uniform(seed1, seed2, r);
        if r < 0.5 then pat(i) := '0'; else pat(i) := '1'; end if;
      end loop;
      uniform(seed1, seed2, r);
      pid := std_logic_vector(to_unsigned(integer(r * 255.0), IDW));

      load_pattern(pat, pid);

      uniform(seed1, seed2, r);
      slen := 30 + integer(r * 60.0);  -- 30..90 cycles
      for i in 1 to slen loop
        uniform(seed1, seed2, r);
        if r < 0.15 then
          s(i) := 'g';
        elsif r < 0.575 then
          s(i) := '0';
        else
          s(i) := '1';
        end if;
      end loop;
      run_stream(s(1 to slen));
    end procedure;

  begin
    do_reset;

    -- Item 1: pattern at the very beginning of the stream
    load_pattern("1011001011010110", x"01");
    run_stream("1011001011010110");

    -- Item 2: pattern at the end of the stream
    load_pattern("1011001011010110", x"02");
    run_stream("0000000000000000" & "1011001011010110");

    -- Item 3: pattern in the middle of the stream
    load_pattern("1011001011010110", x"03");
    run_stream("000" & "1011001011010110" & "111");

    -- Item 4: no match anywhere (near-miss of the pattern, last bit flipped)
    load_pattern("1011001011010110", x"04");
    run_stream("1011001011010111" & "1011001011010111");

    -- Item 5: exactly one match
    load_pattern("1011001011010110", x"05");
    run_stream("11" & "1011001011010110" & "00");

    -- Item 6: multiple, non-overlapping matches
    load_pattern("1011001011010110", x"06");
    run_stream("1011001011010110" & "000" & "1011001011010110" & "111" & "1011001011010110");

    -- Items 7 & 11: overlapping matches with an alternating pattern
    load_pattern("0101010101010101", x"07");
    run_stream("010101010101010101010101010101010101");

    -- Items 8, 10 & 24: genuinely consecutive independent matches every
    -- cycle (all-ones pattern) -- stretched-pulse stress test
    load_pattern("1111111111111111", x"08");
    run_stream("11111111111111111111111");

    -- Item 9: all-zero pattern
    load_pattern("0000000000000000", x"09");
    run_stream("0000" & "0000000000000000" & "0000");

    -- Item 12: pattern longer than the available stream (window never fills)
    load_pattern("1011001011010110", x"0A");
    run_stream("101100101101");

    -- Item 13: invalid din_valid gaps interleaved inside a matching stream.
    load_pattern("1011001011010110", x"0B");
    run_stream("1g0g1g1g0g0g1g0g1g1g0g1g0g1g1g0");

    -- Item 14: multiple pattern loads in sequence, no reset in between
    load_pattern("1011001011010110", x"0C");
    run_stream("00" & "1011001011010110");
    load_pattern("1100110011001100", x"0D");
    run_stream("1100110011001100" & "11");
    load_pattern("1111000011110000", x"0E");
    run_stream("00" & "1111000011110000" & "00");

    -- Item 15: reset applied mid-stream, then resume with a fresh load
    load_pattern("1011001011010110", x"0F");
    do_cycle('B', '1', '1');
    do_cycle('B', '0', '1');
    do_cycle('B', '1', '1');
    do_cycle('B', '0', '1');
    scenario_count16 <= scenario_count16 + 1;
    do_reset;
    load_pattern("1011001011010110", x"10");
    run_stream("1011001011010110");

    -- Item 16: pattern-ID verification across distinct loaded patterns
    load_pattern("1100001111000011", x"5A");
    run_stream("1100001111000011");
    load_pattern("0011110000111100", x"A5");
    run_stream("0011110000111100");

    -- Items 17/18: start/end index correctness deep into a long stream
    load_pattern("1011001011010110", x"11");
    run_stream("011010010111001010110110101101001011" & "1011001011010110" & "0110");

    -- Item 22: boundary -- earliest possible match, first opportunity
    load_pattern("1011001011010110", x"12");
    run_stream("1011001011010110");

    -- Item 23: boundary -- match completes on the very last bit simulated
    load_pattern("1011001011010110", x"13");
    run_stream("01011010010110100101101001011010" & "1011001011010110");

    -- Extra: dense mix of gaps + overlaps + repeats
    load_pattern("0101010101010101", x"14");
    run_stream("g010101010101010101g0101010101g10101010101g0101");

    -- Extra: non-uniform pattern, further stretched-pulse stress
    load_pattern("1010101110101011", x"15");
    run_stream("10101011101010111010101110101011110101011101010111");

    -- Extra: match immediately following a fresh load
    load_pattern("1110001111000111", x"16");
    run_stream("0000000000000000000000000000");
    load_pattern("1001100110011001", x"17");
    run_stream("1001100110011001000");

    -- Item 19/20/21: randomized patterns, streams and invalid gaps
    for r_iter in 1 to 40 loop
      random_scenario;
    end loop;

    report "DUT16 scenarios=" & integer'image(scenario_count16) &
           " errors=" & integer'image(err_count16);

    done16 <= true;
    wait;
  end process stim16;

  ------------------------------------------------------------------
  -- Final summary / simulation end
  ------------------------------------------------------------------
  final_report : process
  begin
    wait until done8 and done16;
    wait for CLK_PERIOD;

    report "==================================================================";
    report "TOTAL SCENARIOS : DUT8=" & integer'image(scenario_count8) &
           "  DUT16=" & integer'image(scenario_count16) &
           "  COMBINED=" & integer'image(scenario_count8 + scenario_count16);
    report "TOTAL ERRORS    : DUT8=" & integer'image(err_count8) &
           "  DUT16=" & integer'image(err_count16);

    if (err_count8 = 0) and (err_count16 = 0) then
      report "*** TEST PASSED ***";
    else
      report "*** TEST FAILED ***" severity error;
    end if;

    -- Stop the free-running clock. With no further scheduled events
    -- anywhere in the design, GHDL ends the simulation on its own --
    -- no std.env dependency, so this works under plain VHDL-93
    -- elaboration as well as VHDL-2008.
    sim_running <= false;
    wait;
  end process final_report;

end architecture sim;
