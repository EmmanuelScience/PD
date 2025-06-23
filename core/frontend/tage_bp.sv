module tage #(
    parameter config_pkg::cva6_cfg_t CVA6Cfg = config_pkg::cva6_cfg_empty,
    parameter type bht_update_t = logic,
    parameter int unsigned NR_ENTRIES = 2048
) (
    // Subsystem Clock - SUBSYSTEM
    input logic clk_i,
    // Asynchronous reset active low - SUBSYSTEM
    input logic rst_ni,
    // Branch prediction flush request - zero
    input logic flush_bp_i,
    // Debug mode state - CSR
    input logic debug_mode_i,
    // Virtual PC - CACHE
    input logic [CVA6Cfg.VLEN-1:0] vpc_i,
    // Update bht with resolved address - EXECUTE
    input bht_update_t bht_update_i,
    input logic [CVA6Cfg.PLEN-1:0] mem_paddr, // Memory physical address - MEMORY
    input  logic [CVA6Cfg.INSTR_PER_FETCH-1:0] cf_mask_i,
    // Prediction from bht - FRONTEND
    output ariane_pkg::bht_prediction_t [CVA6Cfg.INSTR_PER_FETCH-1:0] bht_prediction_o
);

    // TAGE Configuration Parameters
    localparam int NUM_TAGGED_TABLES = 4;  // T1, T2, T3, T4
    localparam int OFFSET = CVA6Cfg.RVC == 1'b1 ? 1 : 2;
    localparam int ROW_ADDR_BITS = $clog2(CVA6Cfg.INSTR_PER_FETCH);
    localparam int ROW_INDEX_BITS = CVA6Cfg.RVC == 1'b1 ? $clog2(CVA6Cfg.INSTR_PER_FETCH) : 1;
    
    // Better size distribution - larger base table, varied tagged table sizes
    localparam int BASE_TABLE_SIZE = NR_ENTRIES;  // Full size for base
    localparam int BASE_INDEX_BITS = $clog2(BASE_TABLE_SIZE);
    
    // Different sizes for tagged tables
    localparam int T1_SIZE = NR_ENTRIES / 8;   // 512 entries
    localparam int T2_SIZE = NR_ENTRIES / 8;   // 512 entries  
    localparam int T3_SIZE = NR_ENTRIES / 16;   // 256 entries
    localparam int T4_SIZE = NR_ENTRIES / 16;   // 256 entries
    
    localparam int T1_INDEX_BITS = $clog2(T1_SIZE);
    localparam int T2_INDEX_BITS = $clog2(T2_SIZE);
    localparam int T3_INDEX_BITS = $clog2(T3_SIZE);
    localparam int T4_INDEX_BITS = $clog2(T4_SIZE);
    
    // History lengths starting from 6 with better progression for higher accuracy
    localparam int T1_HIST_LEN = 4;
    localparam int T2_HIST_LEN = 8;
    localparam int T3_HIST_LEN = 16;
    localparam int T4_HIST_LEN = 32;
    localparam int MAX_HIST_LEN = T4_HIST_LEN;
    
    // Tag widths
    localparam int T1_TAG_WIDTH = 8;
    localparam int T2_TAG_WIDTH = 8;
    localparam int T3_TAG_WIDTH = 9;
    localparam int T4_TAG_WIDTH = 9;
    
    // Useful counter parameters
    localparam int USEFUL_WIDTH = 2;
    localparam int SAT_COUNTER_WIDTH = 3;  // 3-bit saturating counters
    
    // Metadata tracking parameters
    localparam int METADATA_SIZE = 512;  // Size of metadata buffer
    localparam int METADATA_INDEX_BITS = $clog2(METADATA_SIZE);
    
    // Metadata structure for tracking predictions
    typedef struct packed {
        logic valid;
        logic [CVA6Cfg.VLEN-1:0] pc;
        logic [MAX_HIST_LEN-1:0] history_snapshot;  // History at prediction time
        logic [2:0] provider_table;  // Which table provided prediction
        logic [2:0] alt_provider_table;  // Alternative provider
        logic provider_prediction;   // What the provider predicted
        logic alt_prediction;       // What the alt provider predicted
        logic [ROW_INDEX_BITS-1:0] row_index;  // Row index used
        // Store indices and tags for all tables
        logic [BASE_INDEX_BITS-1:0] base_index;
        logic [T1_INDEX_BITS-1:0] t1_index;
        logic [T2_INDEX_BITS-1:0] t2_index;
        logic [T3_INDEX_BITS-1:0] t3_index;
        logic [T4_INDEX_BITS-1:0] t4_index;
        logic [T1_TAG_WIDTH-1:0] t1_tag;
        logic [T2_TAG_WIDTH-1:0] t2_tag;
        logic [T3_TAG_WIDTH-1:0] t3_tag;
        logic [T4_TAG_WIDTH-1:0] t4_tag;
        logic t1_hit, t2_hit, t3_hit, t4_hit;
    } prediction_metadata_t;
    
    // Metadata storage
    prediction_metadata_t metadata_d[METADATA_SIZE-1:0], metadata_q[METADATA_SIZE-1:0];
    logic [METADATA_INDEX_BITS-1:0] metadata_write_ptr_d, metadata_write_ptr_q;
    
    // Global history register
    logic [MAX_HIST_LEN-1:0] global_history, global_history_d;
    
    // Enhanced base predictor table with better initialization
    struct packed {
        logic [1:0] counter;
    } base_table_d[BASE_TABLE_SIZE-1:0][CVA6Cfg.INSTR_PER_FETCH-1:0],
      base_table_q[BASE_TABLE_SIZE-1:0][CVA6Cfg.INSTR_PER_FETCH-1:0];
    
    // Tagged table entry structure
    struct packed {
        logic valid;
        logic [SAT_COUNTER_WIDTH-1:0] counter;
        logic [USEFUL_WIDTH-1:0] useful;
        logic [T1_TAG_WIDTH-1:0] tag;
    } t1_table_d[T1_SIZE-1:0][CVA6Cfg.INSTR_PER_FETCH-1:0],
      t1_table_q[T1_SIZE-1:0][CVA6Cfg.INSTR_PER_FETCH-1:0];
      
    struct packed {
        logic valid;
        logic [SAT_COUNTER_WIDTH-1:0] counter;
        logic [USEFUL_WIDTH-1:0] useful;
        logic [T2_TAG_WIDTH-1:0] tag;
    } t2_table_d[T2_SIZE-1:0][CVA6Cfg.INSTR_PER_FETCH-1:0],
      t2_table_q[T2_SIZE-1:0][CVA6Cfg.INSTR_PER_FETCH-1:0];
      
    struct packed {
        logic valid;
        logic [SAT_COUNTER_WIDTH-1:0] counter;
        logic [USEFUL_WIDTH-1:0] useful;
        logic [T3_TAG_WIDTH-1:0] tag;
    } t3_table_d[T3_SIZE-1:0][CVA6Cfg.INSTR_PER_FETCH-1:0],
      t3_table_q[T3_SIZE-1:0][CVA6Cfg.INSTR_PER_FETCH-1:0];
      
    struct packed {
        logic valid;
        logic [SAT_COUNTER_WIDTH-1:0] counter;
        logic [USEFUL_WIDTH-1:0] useful;
        logic [T4_TAG_WIDTH-1:0] tag;
    } t4_table_q[T4_SIZE-1:0][CVA6Cfg.INSTR_PER_FETCH-1:0],
      t4_table_d[T4_SIZE-1:0][CVA6Cfg.INSTR_PER_FETCH-1:0];
    
    // Index calculation
    logic [BASE_INDEX_BITS-1:0] base_index, base_update_index;
    logic [T1_INDEX_BITS-1:0] t1_index, t1_update_index;
    logic [T2_INDEX_BITS-1:0] t2_index, t2_update_index;
    logic [T3_INDEX_BITS-1:0] t3_index, t3_update_index;
    logic [T4_INDEX_BITS-1:0] t4_index, t4_update_index;
    
    // Tag calculation
    logic [T1_TAG_WIDTH-1:0] t1_tag, t1_update_tag;
    logic [T2_TAG_WIDTH-1:0] t2_tag, t2_update_tag;
    logic [T3_TAG_WIDTH-1:0] t3_tag, t3_update_tag;
    logic [T4_TAG_WIDTH-1:0] t4_tag, t4_update_tag;
    
    // Row index for multi-fetch
    logic [ROW_INDEX_BITS-1:0] row_index, update_row_index;
    
    // Hit detection - NOT USED for per-slot predictions anymore
    logic t1_hit, t2_hit, t3_hit, t4_hit;
    logic t1_update_hit, t2_update_hit, t3_update_hit, t4_update_hit;
    
    // Update-time variables
    prediction_metadata_t update_metadata;
    logic metadata_found;
    logic [2:0] update_provider_table;
    logic [2:0] update_alt_provider_table;
    logic update_provider_prediction;
    logic update_alt_prediction;
    logic [ROW_INDEX_BITS-1:0] update_instruction_slot;
    
    // Variables for metadata storage per instruction slot
    logic [CVA6Cfg.INSTR_PER_FETCH-1:0] local_t1_hit_meta, local_t2_hit_meta, local_t3_hit_meta, local_t4_hit_meta;
    logic [2:0] local_provider_table_meta [CVA6Cfg.INSTR_PER_FETCH-1:0];
    logic [2:0] local_alt_provider_table_meta [CVA6Cfg.INSTR_PER_FETCH-1:0];
    logic local_provider_prediction_meta [CVA6Cfg.INSTR_PER_FETCH-1:0];
    logic local_alt_prediction_meta [CVA6Cfg.INSTR_PER_FETCH-1:0];
    
    // Allocation management
    logic allocate_entry;
    logic [NUM_TAGGED_TABLES-1:0] allocate_mask;
    logic [1:0] allocate_table;
    
    // Enhanced statistics counters
    logic [31:0] base_predictions, base_correct;
    logic [31:0] t1_predictions, t1_correct;
    logic [31:0] t2_predictions, t2_correct;
    logic [31:0] t3_predictions, t3_correct;
    logic [31:0] t4_predictions, t4_correct;
    
    // Allocation tracking statistics
    logic [31:0] t1_allocations, t2_allocations, t3_allocations, t4_allocations;
    logic [31:0] total_allocations, failed_allocations;
    
    // Add total_predictions signal
    logic [31:0] total_predictions;
    
    // Debug counters for metadata tracking
    logic [31:0] metadata_hits, metadata_misses;
    
    // Clock for useful counter reset
    logic [31:0] useful_reset_counter;
    
    if (CVA6Cfg.RVC) begin : gen_update_row_index
        assign row_index = vpc_i[ROW_ADDR_BITS+OFFSET-1:OFFSET];
        assign update_row_index = bht_update_i.pc[ROW_ADDR_BITS+OFFSET-1:OFFSET];
    end else begin
        assign row_index = '0;
        assign update_row_index = '0;
    end
    
    // Enhanced hash functions with path history and better distribution
    function logic [31:0] advanced_hash(input logic [CVA6Cfg.VLEN-1:0] pc, 
                                        input logic [63:0] history, 
                                        input int hist_len,
                                        input int index_bits);
        logic [31:0] hist_masked, pc_bits, path_hash;
        logic [63:0] mask;
        mask = (64'h1 << hist_len) - 1;
        hist_masked = history & mask;
        pc_bits = pc[31:0] >> OFFSET;
        
        // Create path-sensitive hash using PC folding
        path_hash = pc_bits ^ (pc_bits >> hist_len) ^ (pc_bits >> (hist_len*2));
        
        // Multiple hash mixing for better distribution
        return (pc_bits ^ hist_masked ^ (hist_masked << (hist_len % 8)) ^ 
                path_hash ^ (hist_masked >> 1) ^ (pc_bits << 1)) & ((32'h1 << index_bits) - 1);
    endfunction
    
    function logic [15:0] advanced_tag_hash(input logic [CVA6Cfg.VLEN-1:0] pc,
                                           input logic [63:0] history,
                                           input int hist_len,
                                           input int tag_bits);
        logic [31:0] hist_masked, pc_bits, combined;
        logic [63:0] mask;
        mask = (64'h1 << hist_len) - 1;
        hist_masked = history & mask;
        pc_bits = pc[31:0] >> OFFSET;
        
        // Different mixing for tags to avoid index/tag correlation
        combined = (pc_bits >> 1) ^ hist_masked ^ (hist_masked >> 2) ^ 
                  (pc_bits >> 3) ^ (hist_masked << 2) ^ (pc_bits ^ hist_masked);
        return combined[15:0] & ((16'h1 << tag_bits) - 1);
    endfunction
    
    // Index and tag computation for prediction
    assign base_index = vpc_i[BASE_INDEX_BITS+OFFSET+ROW_ADDR_BITS-1:OFFSET+ROW_ADDR_BITS];
    assign t1_index = advanced_hash(vpc_i, global_history, T1_HIST_LEN, T1_INDEX_BITS);
    assign t2_index = advanced_hash(vpc_i, global_history, T2_HIST_LEN, T2_INDEX_BITS);
    assign t3_index = advanced_hash(vpc_i, global_history, T3_HIST_LEN, T3_INDEX_BITS);
    assign t4_index = advanced_hash(vpc_i, global_history, T4_HIST_LEN, T4_INDEX_BITS);
    
    assign t1_tag = advanced_tag_hash(vpc_i, global_history, T1_HIST_LEN, T1_TAG_WIDTH);
    assign t2_tag = advanced_tag_hash(vpc_i, global_history, T2_HIST_LEN, T2_TAG_WIDTH);
    assign t3_tag = advanced_tag_hash(vpc_i, global_history, T3_HIST_LEN, T3_TAG_WIDTH);
    assign t4_tag = advanced_tag_hash(vpc_i, global_history, T4_HIST_LEN, T4_TAG_WIDTH);
    
    // Index and tag computation for updates - use stored history from metadata if found
    logic [MAX_HIST_LEN-1:0] update_history;
    assign update_history = metadata_found ? update_metadata.history_snapshot : global_history;
    
    assign base_update_index = bht_update_i.pc[BASE_INDEX_BITS+OFFSET+ROW_ADDR_BITS-1:OFFSET+ROW_ADDR_BITS];
    assign t1_update_index = advanced_hash(bht_update_i.pc, update_history, T1_HIST_LEN, T1_INDEX_BITS);
    assign t2_update_index = advanced_hash(bht_update_i.pc, update_history, T2_HIST_LEN, T2_INDEX_BITS);
    assign t3_update_index = advanced_hash(bht_update_i.pc, update_history, T3_HIST_LEN, T3_INDEX_BITS);
    assign t4_update_index = advanced_hash(bht_update_i.pc, update_history, T4_HIST_LEN, T4_INDEX_BITS);
    
    assign t1_update_tag = advanced_tag_hash(bht_update_i.pc, update_history, T1_HIST_LEN, T1_TAG_WIDTH);
    assign t2_update_tag = advanced_tag_hash(bht_update_i.pc, update_history, T2_HIST_LEN, T2_TAG_WIDTH);
    assign t3_update_tag = advanced_tag_hash(bht_update_i.pc, update_history, T3_HIST_LEN, T3_TAG_WIDTH);
    assign t4_update_tag = advanced_tag_hash(bht_update_i.pc, update_history, T4_HIST_LEN, T4_TAG_WIDTH);
    
    // Hit detection for prediction - ONLY used for row_index now (not per-slot)
    assign t1_hit = t1_table_q[t1_index][row_index].valid && 
                    (t1_table_q[t1_index][row_index].tag == t1_tag);
    assign t2_hit = t2_table_q[t2_index][row_index].valid && 
                    (t2_table_q[t2_index][row_index].tag == t2_tag);
    assign t3_hit = t3_table_q[t3_index][row_index].valid && 
                    (t3_table_q[t3_index][row_index].tag == t3_tag);
    assign t4_hit = t4_table_q[t4_index][row_index].valid && 
                    (t4_table_q[t4_index][row_index].tag == t4_tag);
    
    // Find metadata for update
    always_comb begin
        metadata_found = 1'b0;
        update_metadata = '0;
        
        // Search for matching PC in metadata buffer if bht is valid
        if (bht_update_i.valid)  begin
            for (int i = 0; i < METADATA_SIZE; i++) begin
                if (metadata_q[i].valid && (metadata_q[i].pc == bht_update_i.pc)) begin
                    metadata_found = 1'b1;
                    update_metadata = metadata_q[i];
                    //$display("Found metadata for PC %h at index %0d, TIME %0t",bht_update_i.pc, i, $time);
                    break;
                end
            end
            if (!metadata_found) begin
                //$display("No metadata found for PC %h, TIME %0t", bht_update_i.pc, $time);
            end
            
            // Use stored row_index from metadata if found, otherwise calculate from PC
            if (metadata_found) begin
                update_instruction_slot = update_metadata.row_index;
            end else begin
                update_instruction_slot = update_row_index;
            end
            
            // Calculate hit detection for updates using the correct instruction slot
            t1_update_hit = t1_table_q[t1_update_index][update_instruction_slot].valid && 
                           (t1_table_q[t1_update_index][update_instruction_slot].tag == t1_update_tag);
            t2_update_hit = t2_table_q[t2_update_index][update_instruction_slot].valid && 
                           (t2_table_q[t2_update_index][update_instruction_slot].tag == t2_update_tag);
            t3_update_hit = t3_table_q[t3_update_index][update_instruction_slot].valid && 
                           (t3_table_q[t3_update_index][update_instruction_slot].tag == t3_update_tag);
            t4_update_hit = t4_table_q[t4_update_index][update_instruction_slot].valid && 
                           (t4_table_q[t4_update_index][update_instruction_slot].tag == t4_update_tag);
            
            // Extract update information from metadata or recalculate
            if (metadata_found) begin
                update_provider_table = update_metadata.provider_table;
                update_alt_provider_table = update_metadata.alt_provider_table;
                update_provider_prediction = update_metadata.provider_prediction;
                update_alt_prediction = update_metadata.alt_prediction;
            end else begin
                // Recalculate provider if metadata not found - use correct instruction slot
                if (t4_update_hit) begin
                    update_provider_table = 3'd4;
                    update_provider_prediction = (t4_table_q[t4_update_index][update_instruction_slot].counter >= 3'b100);
                    if (t3_update_hit) begin
                        update_alt_provider_table = 3'd3;
                        update_alt_prediction = (t3_table_q[t3_update_index][update_instruction_slot].counter >= 3'b100);
                    end else if (t2_update_hit) begin
                        update_alt_provider_table = 3'd2;
                        update_alt_prediction = (t2_table_q[t2_update_index][update_instruction_slot].counter >= 3'b100);
                    end else if (t1_update_hit) begin
                        update_alt_provider_table = 3'd1;
                        update_alt_prediction = (t1_table_q[t1_update_index][update_instruction_slot].counter >= 3'b100);
                    end else begin
                        update_alt_provider_table = 3'd0;
                        update_alt_prediction = base_table_q[base_update_index][update_instruction_slot].counter[1];
                    end
                end else if (t3_update_hit) begin
                    update_provider_table = 3'd3;
                    update_provider_prediction = (t3_table_q[t3_update_index][update_instruction_slot].counter >= 3'b100);
                    if (t2_update_hit) begin
                        update_alt_provider_table = 3'd2;
                        update_alt_prediction = (t2_table_q[t2_update_index][update_instruction_slot].counter >= 3'b100);
                    end else if (t1_update_hit) begin
                        update_alt_provider_table = 3'd1;
                        update_alt_prediction = (t1_table_q[t1_update_index][update_instruction_slot].counter >= 3'b100);
                    end else begin
                        update_alt_provider_table = 3'd0;
                        update_alt_prediction = base_table_q[base_update_index][update_instruction_slot].counter[1];
                    end
                end else if (t2_update_hit) begin
                    update_provider_table = 3'd2;
                    update_provider_prediction = (t2_table_q[t2_update_index][update_instruction_slot].counter >= 3'b100);
                    if (t1_update_hit) begin
                        update_alt_provider_table = 3'd1;
                        update_alt_prediction = (t1_table_q[t1_update_index][update_instruction_slot].counter >= 3'b100);
                    end else begin
                        update_alt_provider_table = 3'd0;
                        update_alt_prediction = base_table_q[base_update_index][update_instruction_slot].counter[1];
                    end
                end else if (t1_update_hit) begin
                    update_provider_table = 3'd1;
                    update_provider_prediction = (t1_table_q[t1_update_index][update_instruction_slot].counter >= 3'b100);
                    update_alt_provider_table = 3'd0;
                    update_alt_prediction = base_table_q[base_update_index][update_instruction_slot].counter[1];
                end else begin
                    update_provider_table = 3'd0;
                    update_provider_prediction = base_table_q[base_update_index][update_instruction_slot].counter[1];
                    update_alt_provider_table = 3'd0;
                    update_alt_prediction = base_table_q[base_update_index][update_instruction_slot].counter[1];
                end
            end
        end else begin
            // Default values when no update
            update_instruction_slot = '0;
            t1_update_hit = 1'b0;
            t2_update_hit = 1'b0;
            t3_update_hit = 1'b0;
            t4_update_hit = 1'b0;
            update_provider_table = 3'd0;
            update_alt_provider_table = 3'd0;
            update_provider_prediction = 1'b0;
            update_alt_prediction = 1'b0;
        end
    end
    
    // Calculate metadata and predictions for all instruction slots FIRST
    always_comb begin
        // Calculate hits and provider info for each instruction slot
        for (int i = 0; i < CVA6Cfg.INSTR_PER_FETCH; i++) begin
            local_t1_hit_meta[i] = t1_table_q[t1_index][i].valid && (t1_table_q[t1_index][i].tag == t1_tag);
            local_t2_hit_meta[i] = t2_table_q[t2_index][i].valid && (t2_table_q[t2_index][i].tag == t2_tag);
            local_t3_hit_meta[i] = t3_table_q[t3_index][i].valid && (t3_table_q[t3_index][i].tag == t3_tag);
            local_t4_hit_meta[i] = t4_table_q[t4_index][i].valid && (t4_table_q[t4_index][i].tag == t4_tag);
            
            // Calculate provider and alternative provider for this instruction slot
            if (local_t4_hit_meta[i]) begin
                local_provider_table_meta[i] = 3'd4;
                local_provider_prediction_meta[i] = (t4_table_q[t4_index][i].counter >= 3'b100);
                if (local_t3_hit_meta[i]) begin
                    local_alt_provider_table_meta[i] = 3'd3;
                    local_alt_prediction_meta[i] = (t3_table_q[t3_index][i].counter >= 3'b100);
                end else if (local_t2_hit_meta[i]) begin
                    local_alt_provider_table_meta[i] = 3'd2;
                    local_alt_prediction_meta[i] = (t2_table_q[t2_index][i].counter >= 3'b100);
                end else if (local_t1_hit_meta[i]) begin
                    local_alt_provider_table_meta[i] = 3'd1;
                    local_alt_prediction_meta[i] = (t1_table_q[t1_index][i].counter >= 3'b100);
                end else begin
                    local_alt_provider_table_meta[i] = 3'd0;
                    local_alt_prediction_meta[i] = base_table_q[base_index][i].counter[1];
                end
            end else if (local_t3_hit_meta[i]) begin
                local_provider_table_meta[i] = 3'd3;
                local_provider_prediction_meta[i] = (t3_table_q[t3_index][i].counter >= 3'b100);
                if (local_t2_hit_meta[i]) begin
                    local_alt_provider_table_meta[i] = 3'd2;
                    local_alt_prediction_meta[i] = (t2_table_q[t2_index][i].counter >= 3'b100);
                end else if (local_t1_hit_meta[i]) begin
                    local_alt_provider_table_meta[i] = 3'd1;
                    local_alt_prediction_meta[i] = (t1_table_q[t1_index][i].counter >= 3'b100);
                end else begin
                    local_alt_provider_table_meta[i] = 3'd0;
                    local_alt_prediction_meta[i] = base_table_q[base_index][i].counter[1];
                end
            end else if (local_t2_hit_meta[i]) begin
                local_provider_table_meta[i] = 3'd2;
                local_provider_prediction_meta[i] = (t2_table_q[t2_index][i].counter >= 3'b100);
                if (local_t1_hit_meta[i]) begin
                    local_alt_provider_table_meta[i] = 3'd1;
                    local_alt_prediction_meta[i] = (t1_table_q[t1_index][i].counter >= 3'b100);
                end else begin
                    local_alt_provider_table_meta[i] = 3'd0;
                    local_alt_prediction_meta[i] = base_table_q[base_index][i].counter[1];
                end
            end else if (local_t1_hit_meta[i]) begin
                local_provider_table_meta[i] = 3'd1;
                local_provider_prediction_meta[i] = (t1_table_q[t1_index][i].counter >= 3'b100);
                local_alt_provider_table_meta[i] = 3'd0;
                local_alt_prediction_meta[i] = base_table_q[base_index][i].counter[1];
            end else begin
                local_provider_table_meta[i] = 3'd0;
                local_provider_prediction_meta[i] = base_table_q[base_index][i].counter[1];
                local_alt_provider_table_meta[i] = 3'd0;
                local_alt_prediction_meta[i] = base_table_q[base_index][i].counter[1];
            end
        end
    end
    
    // Prediction output generation - use the SAME metadata calculated above
    for (genvar i = 0; i < CVA6Cfg.INSTR_PER_FETCH; i++) begin : gen_predictions
        assign bht_prediction_o[i].valid = 1'b1;
        assign bht_prediction_o[i].taken = local_provider_prediction_meta[i];
    end
    
    // Store metadata for predictions
    always_comb begin
        metadata_d = metadata_q;
        metadata_write_ptr_d = metadata_write_ptr_q;
        
        // Only store metadata when we have a valid prediction request
        for (int i = 0; i < CVA6Cfg.INSTR_PER_FETCH; i++) begin
            if (cf_mask_i[i]) begin
                logic [CVA6Cfg.VLEN-1:0] instruction_pc;
                logic metadata_exists;
                
                // Calculate the exact PC for this instruction
                instruction_pc = vpc_i + i * (CVA6Cfg.RVC ? 32'd2 : 32'd4);
                
                // Check if metadata already exists for this PC
                metadata_exists = 1'b0;
                for (int j = 0; j < METADATA_SIZE; j++) begin
                    if (metadata_q[j].valid && (metadata_q[j].pc == instruction_pc)) begin
                        metadata_exists = 1'b1;
                        break;
                    end
                end
                
                // Only store if metadata doesn't already exist
                if (!metadata_exists) begin
                    // Store metadata for current prediction using already calculated values
                    metadata_d[metadata_write_ptr_q].valid = 1'b1;
                    metadata_d[metadata_write_ptr_q].pc = instruction_pc;
                    metadata_d[metadata_write_ptr_q].history_snapshot = global_history;
                    metadata_d[metadata_write_ptr_q].provider_table = local_provider_table_meta[i];
                    metadata_d[metadata_write_ptr_q].alt_provider_table = local_alt_provider_table_meta[i];
                    metadata_d[metadata_write_ptr_q].provider_prediction = local_provider_prediction_meta[i];
                    metadata_d[metadata_write_ptr_q].alt_prediction = local_alt_prediction_meta[i];
                    metadata_d[metadata_write_ptr_q].row_index = i;  // Store the actual row index used
                    metadata_d[metadata_write_ptr_q].base_index = base_index;
                    metadata_d[metadata_write_ptr_q].t1_index = t1_index;
                    metadata_d[metadata_write_ptr_q].t2_index = t2_index;
                    metadata_d[metadata_write_ptr_q].t3_index = t3_index;
                    metadata_d[metadata_write_ptr_q].t4_index = t4_index;
                    metadata_d[metadata_write_ptr_q].t1_tag = t1_tag;
                    metadata_d[metadata_write_ptr_q].t2_tag = t2_tag;
                    metadata_d[metadata_write_ptr_q].t3_tag = t3_tag;
                    metadata_d[metadata_write_ptr_q].t4_tag = t4_tag;
                    metadata_d[metadata_write_ptr_q].t1_hit = local_t1_hit_meta[i];
                    metadata_d[metadata_write_ptr_q].t2_hit = local_t2_hit_meta[i];
                    metadata_d[metadata_write_ptr_q].t3_hit = local_t3_hit_meta[i];
                    metadata_d[metadata_write_ptr_q].t4_hit = local_t4_hit_meta[i];
                
                    // Increment write pointer
                    metadata_write_ptr_d = metadata_write_ptr_q + 1;

                    //$display("Storing metadata for PC: %h, write_ptr: %0d, TIME: %0t", metadata_d[metadata_write_ptr_q].pc, metadata_write_ptr_q, $time);
                end
            end
        end
        
        // Clear metadata entry on update
        if (bht_update_i.valid) begin
            for (int i = 0; i < METADATA_SIZE; i++) begin
                if (metadata_q[i].valid && (metadata_q[i].pc == bht_update_i.pc)) begin
                    metadata_d[i].valid = 1'b0;
                    //$display("Clearing metadata for PC: %h at index: %0d, TIME: %0t", bht_update_i.pc, i, $time);
                    break;
                end
            end
        end
    end
    
    // More aggressive allocation - allocate on any misprediction
    always_comb begin
        allocate_entry = 1'b0;
        allocate_mask = '0;
        allocate_table = 2'b00;
        
        if (bht_update_i.valid && ((CVA6Cfg.DebugEn && !debug_mode_i) || !CVA6Cfg.DebugEn)) begin
            // Allocate on any misprediction (more aggressive)
            if (update_provider_prediction != bht_update_i.taken) begin
                allocate_entry = 1'b1;
                
                // Try to allocate in tables higher than current provider
                if (update_provider_table < 3'd4 && !t4_update_hit) allocate_mask[3] = 1'b1;
                if (update_provider_table < 3'd3 && !t3_update_hit) allocate_mask[2] = 1'b1;
                if (update_provider_table < 3'd2 && !t2_update_hit) allocate_mask[1] = 1'b1;
                if (update_provider_table < 3'd1 && !t1_update_hit) allocate_mask[0] = 1'b1;
                
                // Prefer lower tables for better training
                if (allocate_mask[0]) allocate_table = 2'b00;
                else if (allocate_mask[1]) allocate_table = 2'b01;
                else if (allocate_mask[2]) allocate_table = 2'b10;
                else if (allocate_mask[3]) allocate_table = 2'b11;
                else allocate_entry = 1'b0;
            end
        end
    end
    
    // Main update logic
    always_comb begin
        base_table_d = base_table_q;
        t1_table_d = t1_table_q;
        t2_table_d = t2_table_q;
        t3_table_d = t3_table_q;
        t4_table_d = t4_table_q;
        global_history_d = global_history;
        
        if (bht_update_i.valid && ((CVA6Cfg.DebugEn && !debug_mode_i) || !CVA6Cfg.DebugEn)) begin
            // ALWAYS update global history regardless of metadata
            global_history_d = (global_history << 1) | bht_update_i.taken;
            
            // Update base predictor with better saturation logic
            if (base_table_q[base_update_index][update_instruction_slot].counter == 2'b11) begin
                if (!bht_update_i.taken)
                    base_table_d[base_update_index][update_instruction_slot].counter = 
                        base_table_q[base_update_index][update_instruction_slot].counter - 1;
            end else if (base_table_q[base_update_index][update_instruction_slot].counter == 2'b00) begin
                if (bht_update_i.taken)
                    base_table_d[base_update_index][update_instruction_slot].counter = 
                        base_table_q[base_update_index][update_instruction_slot].counter + 1;
            end else begin
                if (bht_update_i.taken)
                    base_table_d[base_update_index][update_instruction_slot].counter = 
                        base_table_q[base_update_index][update_instruction_slot].counter + 1;
                else
                    base_table_d[base_update_index][update_instruction_slot].counter = 
                        base_table_q[base_update_index][update_instruction_slot].counter - 1;
            end
            
            // Update tagged tables if hit
            if (t1_update_hit) begin
                if (t1_table_q[t1_update_index][update_instruction_slot].counter == {SAT_COUNTER_WIDTH{1'b1}}) begin
                    if (!bht_update_i.taken)
                        t1_table_d[t1_update_index][update_instruction_slot].counter = 
                            t1_table_q[t1_update_index][update_instruction_slot].counter - 1;
                end else if (t1_table_q[t1_update_index][update_instruction_slot].counter == '0) begin
                    if (bht_update_i.taken)
                        t1_table_d[t1_update_index][update_instruction_slot].counter = 
                            t1_table_q[t1_update_index][update_instruction_slot].counter + 1;
                end else begin
                    if (bht_update_i.taken)
                        t1_table_d[t1_update_index][update_instruction_slot].counter = 
                            t1_table_q[t1_update_index][update_instruction_slot].counter + 1;
                    else
                        t1_table_d[t1_update_index][update_instruction_slot].counter = 
                            t1_table_q[t1_update_index][update_instruction_slot].counter - 1;
                end
            end
            
            if (t2_update_hit) begin
                if (t2_table_q[t2_update_index][update_instruction_slot].counter == {SAT_COUNTER_WIDTH{1'b1}}) begin
                    if (!bht_update_i.taken)
                        t2_table_d[t2_update_index][update_instruction_slot].counter = 
                            t2_table_q[t2_update_index][update_instruction_slot].counter - 1;
                end else if (t2_table_q[t2_update_index][update_instruction_slot].counter == '0) begin
                    if (bht_update_i.taken)
                        t2_table_d[t2_update_index][update_instruction_slot].counter = 
                            t2_table_q[t2_update_index][update_instruction_slot].counter + 1;
                end else begin
                    if (bht_update_i.taken)
                        t2_table_d[t2_update_index][update_instruction_slot].counter = 
                            t2_table_q[t2_update_index][update_instruction_slot].counter + 1;
                    else
                        t2_table_d[t2_update_index][update_instruction_slot].counter = 
                            t2_table_q[t2_update_index][update_instruction_slot].counter - 1;
                end
            end
            
            if (t3_update_hit) begin
                if (t3_table_q[t3_update_index][update_instruction_slot].counter == {SAT_COUNTER_WIDTH{1'b1}}) begin
                    if (!bht_update_i.taken)
                        t3_table_d[t3_update_index][update_instruction_slot].counter = 
                            t3_table_q[t3_update_index][update_instruction_slot].counter - 1;
                end else if (t3_table_q[t3_update_index][update_instruction_slot].counter == '0) begin
                    if (bht_update_i.taken)
                        t3_table_d[t3_update_index][update_instruction_slot].counter = 
                            t3_table_q[t3_update_index][update_instruction_slot].counter + 1;
                end else begin
                    if (bht_update_i.taken)
                        t3_table_d[t3_update_index][update_instruction_slot].counter = 
                            t3_table_q[t3_update_index][update_instruction_slot].counter + 1;
                    else
                        t3_table_d[t3_update_index][update_instruction_slot].counter = 
                            t3_table_q[t3_update_index][update_instruction_slot].counter - 1;
                end
            end
            
            if (t4_update_hit) begin
                if (t4_table_q[t4_update_index][update_instruction_slot].counter == {SAT_COUNTER_WIDTH{1'b1}}) begin
                    if (!bht_update_i.taken)
                        t4_table_d[t4_update_index][update_instruction_slot].counter = 
                            t4_table_q[t4_update_index][update_instruction_slot].counter - 1;
                end else if (t4_table_q[t4_update_index][update_instruction_slot].counter == '0) begin
                    if (bht_update_i.taken)
                        t4_table_d[t4_update_index][update_instruction_slot].counter = 
                            t4_table_q[t4_update_index][update_instruction_slot].counter + 1;
                end else begin
                    if (bht_update_i.taken)
                        t4_table_d[t4_update_index][update_instruction_slot].counter = 
                            t4_table_q[t4_update_index][update_instruction_slot].counter + 1;
                    else
                        t4_table_d[t4_update_index][update_instruction_slot].counter = 
                            t4_table_q[t4_update_index][update_instruction_slot].counter - 1;
                end
            end
            
            // Useful counter management - only if metadata found
            if (metadata_found && update_provider_prediction != update_alt_prediction) begin
                if (update_provider_prediction == bht_update_i.taken) begin
                    // Provider was correct, increment useful counter
                    case (update_provider_table)
                        3'd1: if (t1_table_q[t1_update_index][update_instruction_slot].useful != {USEFUL_WIDTH{1'b1}})
                                t1_table_d[t1_update_index][update_instruction_slot].useful = 
                                    t1_table_q[t1_update_index][update_instruction_slot].useful + 1;
                        3'd2: if (t2_table_q[t2_update_index][update_instruction_slot].useful != {USEFUL_WIDTH{1'b1}})
                                t2_table_d[t2_update_index][update_instruction_slot].useful = 
                                    t2_table_q[t2_update_index][update_instruction_slot].useful + 1;
                        3'd3: if (t3_table_q[t3_update_index][update_instruction_slot].useful != {USEFUL_WIDTH{1'b1}})
                                t3_table_d[t3_update_index][update_instruction_slot].useful = 
                                    t3_table_q[t3_update_index][update_instruction_slot].useful + 1;
                        3'd4: if (t4_table_q[t4_update_index][update_instruction_slot].useful != {USEFUL_WIDTH{1'b1}})
                                t4_table_d[t4_update_index][update_instruction_slot].useful = 
                                    t4_table_q[t4_update_index][update_instruction_slot].useful + 1;
                    endcase
                end else begin
                    // Provider was wrong, decrement useful counter
                    case (update_provider_table)
                        3'd1: if (t1_table_q[t1_update_index][update_instruction_slot].useful != '0)
                                t1_table_d[t1_update_index][update_instruction_slot].useful = 
                                    t1_table_q[t1_update_index][update_instruction_slot].useful - 1;
                        3'd2: if (t2_table_q[t2_update_index][update_instruction_slot].useful != '0)
                                t2_table_d[t2_update_index][update_instruction_slot].useful = 
                                    t2_table_q[t2_update_index][update_instruction_slot].useful - 1;
                        3'd3: if (t3_table_q[t3_update_index][update_instruction_slot].useful != '0)
                                t3_table_d[t3_update_index][update_instruction_slot].useful = 
                                    t3_table_q[t3_update_index][update_instruction_slot].useful - 1;
                        3'd4: if (t4_table_q[t4_update_index][update_instruction_slot].useful != '0)
                                t4_table_d[t4_update_index][update_instruction_slot].useful = 
                                    t4_table_q[t4_update_index][update_instruction_slot].useful - 1;
                    endcase
                end
            end
            
            // More aggressive allocation with immediate replacement
            if (allocate_entry) begin
                case (allocate_table)
                    2'b00: begin  // Allocate in T1
                        t1_table_d[t1_update_index][update_instruction_slot].valid = 1'b1;
                        t1_table_d[t1_update_index][update_instruction_slot].tag = t1_update_tag;
                        t1_table_d[t1_update_index][update_instruction_slot].counter = 
                            bht_update_i.taken ? 3'b100 : 3'b011;  // Start at threshold
                        t1_table_d[t1_update_index][update_instruction_slot].useful = 2'b01; // Start with some usefulness
                    end
                    2'b01: begin  // Allocate in T2
                        t2_table_d[t2_update_index][update_instruction_slot].valid = 1'b1;
                        t2_table_d[t2_update_index][update_instruction_slot].tag = t2_update_tag;
                        t2_table_d[t2_update_index][update_instruction_slot].counter = 
                            bht_update_i.taken ? 3'b100 : 3'b011;  // Start at threshold
                        t2_table_d[t2_update_index][update_instruction_slot].useful = 2'b01; // Start with some usefulness
                    end
                    2'b10: begin  // Allocate in T3
                        t3_table_d[t3_update_index][update_instruction_slot].valid = 1'b1;
                        t3_table_d[t3_update_index][update_instruction_slot].tag = t3_update_tag;
                        t3_table_d[t3_update_index][update_instruction_slot].counter = 
                            bht_update_i.taken ? 3'b100 : 3'b011;  // Start at threshold
                        t3_table_d[t3_update_index][update_instruction_slot].useful = 2'b01; // Start with some usefulness
                    end
                    2'b11: begin  // Allocate in T4
                        t4_table_d[t4_update_index][update_instruction_slot].valid = 1'b1;
                        t4_table_d[t4_update_index][update_instruction_slot].tag = t4_update_tag;
                        t4_table_d[t4_update_index][update_instruction_slot].counter = 
                            bht_update_i.taken ? 3'b100 : 3'b011;  // Start at threshold
                        t4_table_d[t4_update_index][update_instruction_slot].useful = 2'b01; // Start with some usefulness
                    end
                endcase
            end
        end
    end
    
    // Sequential logic
    always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            global_history <= '0;
            useful_reset_counter <= '0;
            metadata_write_ptr_q <= '0;
            
            // Statistics reset
            base_predictions <= '0;
            base_correct <= '0;
            t1_predictions <= '0;
            t1_correct <= '0;
            t2_predictions <= '0;
            t2_correct <= '0;
            t3_predictions <= '0;
            t3_correct <= '0;
            t4_predictions <= '0;
            t4_correct <= '0;
            
            // Allocation statistics reset
            t1_allocations <= '0;
            t2_allocations <= '0;
            t3_allocations <= '0;
            t4_allocations <= '0;
            total_allocations <= '0;
            failed_allocations <= '0;
            
            // Debug counters reset
            metadata_hits <= '0;
            metadata_misses <= '0;
            
            // Initialize metadata buffer
            for (int i = 0; i < METADATA_SIZE; i++) begin
                metadata_q[i].valid = 1'b0;
            end
            
            // Initialize base table with better initialization (weakly not taken)
            for (int i = 0; i < BASE_TABLE_SIZE; i++) begin
                for (int j = 0; j < CVA6Cfg.INSTR_PER_FETCH; j++) begin
                    base_table_q[i][j].counter = 2'b01;  // Weakly not taken
                end
            end
            
            // Initialize tagged tables
            for (int i = 0; i < T1_SIZE; i++) begin
                for (int j = 0; j < CVA6Cfg.INSTR_PER_FETCH; j++) begin
                    t1_table_q[i][j].valid = 1'b0;
                    t1_table_q[i][j].counter = 3'b011;  // Weakly not taken
                    t1_table_q[i][j].useful = '0;
                    t1_table_q[i][j].tag = '0;
                end
            end
            
            for (int i = 0; i < T2_SIZE; i++) begin
                for (int j = 0; j < CVA6Cfg.INSTR_PER_FETCH; j++) begin
                    t2_table_q[i][j].valid = 1'b0;
                    t2_table_q[i][j].counter = 3'b011;  // Weakly not taken
                    t2_table_q[i][j].useful = '0;
                    t2_table_q[i][j].tag = '0;
                end
            end
            
            for (int i = 0; i < T3_SIZE; i++) begin
                for (int j = 0; j < CVA6Cfg.INSTR_PER_FETCH; j++) begin
                    t3_table_q[i][j].valid = 1'b0;
                    t3_table_q[i][j].counter = 3'b011;  // Weakly not taken
                    t3_table_q[i][j].useful = '0;
                    t3_table_q[i][j].tag = '0;
                end
            end
            
            for (int i = 0; i < T4_SIZE; i++) begin
                for (int j = 0; j < CVA6Cfg.INSTR_PER_FETCH; j++) begin
                    t4_table_q[i][j].valid = 1'b0;
                    t4_table_q[i][j].counter = 3'b011;  // Weakly not taken
                    t4_table_q[i][j].useful = '0;
                    t4_table_q[i][j].tag = '0;
                end
            end
            
        end else begin
            // Flush logic
            if (flush_bp_i) begin

                $display("TAGE BP: Flushing all tables and metadata");
                global_history <= '0;
                
                // Clear metadata buffer
                for (int i = 0; i < METADATA_SIZE; i++) begin
                    metadata_q[i].valid <= 1'b0;
                end
                metadata_write_ptr_q <= '0;
                
                // Reset all valid bits
                for (int i = 0; i < T1_SIZE; i++) begin
                    for (int j = 0; j < CVA6Cfg.INSTR_PER_FETCH; j++) begin
                        t1_table_q[i][j].valid <= 1'b0;
                    end
                end
                for (int i = 0; i < T2_SIZE; i++) begin
                    for (int j = 0; j < CVA6Cfg.INSTR_PER_FETCH; j++) begin
                        t2_table_q[i][j].valid <= 1'b0;
                    end
                end
                for (int i = 0; i < T3_SIZE; i++) begin
                    for (int j = 0; j < CVA6Cfg.INSTR_PER_FETCH; j++) begin
                        t3_table_q[i][j].valid <= 1'b0;
                    end
                end
                for (int i = 0; i < T4_SIZE; i++) begin
                    for (int j = 0; j < CVA6Cfg.INSTR_PER_FETCH; j++) begin
                        t4_table_q[i][j].valid <= 1'b0;
                    end
                end
                
                // Reset base table to weakly not taken
                for (int i = 0; i < BASE_TABLE_SIZE; i++) begin
                    for (int j = 0; j < CVA6Cfg.INSTR_PER_FETCH; j++) begin
                        base_table_q[i][j].counter <= 2'b01;  // Weakly not taken
                    end
                end
            end else begin
                // Normal operation
                global_history <= global_history_d;
                metadata_q <= metadata_d;
                metadata_write_ptr_q <= metadata_write_ptr_d;
                
                base_table_q <= base_table_d;
                t1_table_q <= t1_table_d;
                t2_table_q <= t2_table_d;
                t3_table_q <= t3_table_d;
                t4_table_q <= t4_table_d;
                
                // Useful counter reset mechanism (every 256 cycles)
                useful_reset_counter <= useful_reset_counter + 1;
                if (useful_reset_counter == 16'hFF) begin
                    for (int i = 0; i < T1_SIZE; i++) begin
                        for (int j = 0; j < CVA6Cfg.INSTR_PER_FETCH; j++) begin
                            t1_table_q[i][j].useful = t1_table_q[i][j].useful >> 1;
                        end
                    end
                    for (int i = 0; i < T2_SIZE; i++) begin
                        for (int j = 0; j < CVA6Cfg.INSTR_PER_FETCH; j++) begin
                            t2_table_q[i][j].useful = t2_table_q[i][j].useful >> 1;
                        end
                    end
                    for (int i = 0; i < T3_SIZE; i++) begin
                        for (int j = 0; j < CVA6Cfg.INSTR_PER_FETCH; j++) begin
                            t3_table_q[i][j].useful = t3_table_q[i][j].useful >> 1;
                        end
                    end
                    for (int i = 0; i < T4_SIZE; i++) begin
                        for (int j = 0; j < CVA6Cfg.INSTR_PER_FETCH; j++) begin
                            t4_table_q[i][j].useful = t4_table_q[i][j].useful >> 1;
                        end
                    end
                end
                
                // Track allocation attempts only
                if (allocate_entry) begin
                    total_allocations <= total_allocations + 1;
                    case (allocate_table)
                        2'b00: t1_allocations <= t1_allocations + 1;
                        2'b01: t2_allocations <= t2_allocations + 1;
                        2'b10: t3_allocations <= t3_allocations + 1;
                        2'b11: t4_allocations <= t4_allocations + 1;
                    endcase
                end else if (bht_update_i.valid && 
                           (update_provider_prediction != bht_update_i.taken)) begin
                    // Misprediction but no allocation
                    failed_allocations <= failed_allocations + 1;
                end
                
                // Track prediction statistics - count ALL updates
                if (bht_update_i.valid) begin
                    // Track metadata hits/misses
                    if (metadata_found) begin
                        metadata_hits <= metadata_hits + 1;
                    end else begin
                        metadata_misses <= metadata_misses + 1;
                    end
                    
                    case (update_provider_table)
                        3'd0: begin
                            base_predictions <= base_predictions + 1;
                            if (update_provider_prediction == bht_update_i.taken) begin
                                base_correct <= base_correct + 1;
                            end
                        end
                        3'd1: begin
                            t1_predictions <= t1_predictions + 1;
                            if (update_provider_prediction == bht_update_i.taken) begin
                                t1_correct <= t1_correct + 1;
                            end
                        end
                        3'd2: begin
                            t2_predictions <= t2_predictions + 1;
                            if (update_provider_prediction == bht_update_i.taken) begin
                                t2_correct <= t2_correct + 1;
                            end
                        end
                        3'd3: begin
                            t3_predictions <= t3_predictions + 1;
                            if (update_provider_prediction == bht_update_i.taken) begin
                                t3_correct <= t3_correct + 1;
                            end
                        end
                        3'd4: begin
                            t4_predictions <= t4_predictions + 1;
                            if (update_provider_prediction == bht_update_i.taken) begin
                                t4_correct <= t4_correct + 1;
                            end
                        end
                    endcase
                end
            end
        end
    end
    logic [31:0] overall_correct;
    // Enhanced statistics display
    always @(posedge clk_i) begin
        /*
        if (mem_paddr != '0) begin
            // Check if writing to tohost (simulation end)
            if (mem_paddr[31:0] == 32'h80001000) begin  // Common tohost address
                $display("========================================");
                $display("       TAGE PREDICTOR STATISTICS");
                $display("========================================");
                $display("TABLE SIZES:");
                $display("  Base Table: %0d entries", BASE_TABLE_SIZE);
                $display("  T1 Table:   %0d entries (hist=%0d)", T1_SIZE, T1_HIST_LEN);
                $display("  T2 Table:   %0d entries (hist=%0d)", T2_SIZE, T2_HIST_LEN);
                $display("  T3 Table:   %0d entries (hist=%0d)", T3_SIZE, T3_HIST_LEN);
                $display("  T4 Table:   %0d entries (hist=%0d)", T4_SIZE, T4_HIST_LEN);
                $display("");
                $display("PREDICTION STATISTICS:");
                $display("Base Table:  %0d predictions, %0d correct (%.2f%%)", 
                         base_predictions, base_correct, 
                         base_predictions > 0 ? (real'(base_correct)/real'(base_predictions))*100.0 : 0.0);
                $display("T1 Table:    %0d predictions, %0d correct (%.2f%%)", 
                         t1_predictions, t1_correct,
                         t1_predictions > 0 ? (real'(t1_correct)/real'(t1_predictions))*100.0 : 0.0);
                $display("T2 Table:    %0d predictions, %0d correct (%.2f%%)", 
                         t2_predictions, t2_correct,
                         t2_predictions > 0 ? (real'(t2_correct)/real'(t2_predictions))*100.0 : 0.0);
                $display("T3 Table:    %0d predictions, %0d correct (%.2f%%)", 
                         t3_predictions, t3_correct,
                         t3_predictions > 0 ? (real'(t3_correct)/real'(t3_predictions))*100.0 : 0.0);
                $display("T4 Table:    %0d predictions, %0d correct (%.2f%%)", 
                         t4_predictions, t4_correct,
                         t4_predictions > 0 ? (real'(t4_correct)/real'(t4_predictions))*100.0 : 0.0);
                $display("");
                $display("ALLOCATION STATISTICS:");
                $display("Total Allocations:  %0d", total_allocations);
                $display("Failed Allocations: %0d", failed_allocations);
                $display("T1 Allocations:     %0d", t1_allocations);
                $display("T2 Allocations:     %0d", t2_allocations);
                $display("T3 Allocations:     %0d", t3_allocations);
                $display("T4 Allocations:     %0d", t4_allocations);
                $display("");
                $display("METADATA STATISTICS:");
                $display("Metadata Hits:      %0d", metadata_hits);
                $display("Metadata Misses:    %0d", metadata_misses);
                if ((metadata_hits + metadata_misses) > 0) begin
                    $display("Metadata Hit Rate:  %.2f%%", 
                             (real'(metadata_hits)/real'(metadata_hits + metadata_misses))*100.0);
                end
                $display("");
                
                total_predictions = base_predictions + t1_predictions + t2_predictions + t3_predictions + t4_predictions;
                overall_correct = base_correct + t1_correct + t2_correct + t3_correct + t4_correct;
                
                if (total_predictions > 0) begin
                    $display("TABLE USAGE:");
                    $display("Base: %.1f%%, T1: %.1f%%, T2: %.1f%%, T3: %.1f%%, T4: %.1f%%",
                             (real'(base_predictions)/real'(total_predictions))*100.0,
                             (real'(t1_predictions)/real'(total_predictions))*100.0,
                             (real'(t2_predictions)/real'(total_predictions))*100.0,
                             (real'(t3_predictions)/real'(total_predictions))*100.0,
                             (real'(t4_predictions)/real'(total_predictions))*100.0);
                    $display("");
                    $display("TOTAL TAGE UPDATES: %0d", total_predictions);
                    $display("OVERALL TAGE ACCURACY: %.2f%%", 
                             (real'(overall_correct)/real'(total_predictions))*100.0);
                end
                $display("========================================");
            end
        end
        */
    end

endmodule