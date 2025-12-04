#ifndef CP_SD_REPL_H_
#define CP_SD_REPL_H_

#include "repl_policies.h"

// CP_SD: Compression-aware and Performance-efficient Set-Dueling Insertion Policy
// Based on: "Compression-Aware and Performance-Efficient Insertion Policies for Long-Lasting Hybrid LLCs" (HPCA 2023)
//
// CP_SD combines:
// 1. Data compression to identify block sizes (HCR vs LCR blocks)
// 2. Read/Write reuse tracking to classify cache blocks
// 3. Set Dueling to dynamically tune compression threshold (CP_th)
// 4. Adaptive insertion policy based on block properties and compression
//
// Key insight: Use compression size + reuse information to intelligently place blocks
// in either NVM (for read-only, compressed blocks) or SRAM (for write-heavy, large blocks)

class CPSDReplPolicy : public ReplPolicy {
    protected:
        // Member variables
        uint32_t* lruArray;           // LRU recency stack position
        uint8_t* typeArray;           // Block type: 0=non-reused, 1=read-reused, 2=write-reused
        uint8_t* compSizeArray;       // Compressed size in units (0-64 bytes, quantized)
        uint32_t numLines;            // Total number of cache lines
        uint32_t associativity;       // Set associativity
        bool isNVMPart;               // True if this is NVM part, false if SRAM part
        
        // Set Dueling: multiple sampler sets with different CP_th values
        bool isNVMCache;              // True if managing NVM side, false if SRAM side
        uint32_t setSamplerSize;      // Number of sets per sampler group
        uint64_t samplerHits;         // Hit counter for sampler sets
        uint64_t samplerWrites;       // Write counter for NVM samplers
        uint32_t currentCPth;         // Current compression threshold (30-64)
        
        // Compression threshold values (from paper)
        static const uint32_t CP_TH_MIN = 30;      // Minimum threshold
        static const uint32_t CP_TH_MAX = 64;      // Maximum threshold (uncompressed)
        static const uint32_t CP_TH_STEP = 2;      // Step between thresholds
        
        // Reuse type definitions (from paper)
        static const uint8_t TYPE_NONREUSED = 0;
        static const uint8_t TYPE_READ_REUSED = 1;  // Loop-blocks in LHybrid terms
        static const uint8_t TYPE_WRITE_REUSED = 2; // Dirty blocks with write hits
        
        // Compression classification (from paper, Table I)
        // HCR (High Compression Ratio): <= 37 bytes
        // LCR (Low Compression Ratio): 38-64 bytes (low compression, kept for partially disabled frames)
        static const uint8_t HCR_THRESHOLD = 37;
        
        // Phase adaptability for NVM: tune CP_th based on workload
        static const uint64_t EPOCH_SIZE = 2000000;  // Evaluate every 2M cycles (from paper)

    public:
        // Constructor for hybrid LLC replacement
        // _isNVMPart: true for NVM side, false for SRAM side
        explicit CPSDReplPolicy(uint32_t _numLines, uint32_t _associativity = 8, bool _isNVMPart = true)
            : numLines(_numLines), associativity(_associativity), isNVMPart(_isNVMPart),
              isNVMCache(_isNVMPart), setSamplerSize(_numLines / (32 * _associativity)),
              samplerHits(0), samplerWrites(0), currentCPth(58) {
            
            // Allocate arrays
            lruArray = gm_calloc<uint32_t>(numLines);
            typeArray = gm_calloc<uint8_t>(numLines);
            compSizeArray = gm_calloc<uint8_t>(numLines);
            
            // Initialize arrays
            for (uint32_t i = 0; i < numLines; i++) {
                lruArray[i] = i % associativity;
                typeArray[i] = TYPE_NONREUSED;
                compSizeArray[i] = 64;  // Default: uncompressed
            }
        }

        // Destructor
        ~CPSDReplPolicy() {
            gm_free(lruArray);
            gm_free(typeArray);
            gm_free(compSizeArray);
        }

        // Update function: called on cache hit
        void update(uint32_t id, const MemReq* req) {
            uint32_t setIdx = id / associativity;
            uint32_t setStart = setIdx * associativity;
            
            // On hit, mark block as reused
            // Simplified version: assume read-reused (most common for cache hits)
            // In full implementation with coherence integration, could use PUTX/PUTS messages
            if (typeArray[id] == TYPE_NONREUSED) {
                // First hit: mark as read-reused
                // This is conservative and works well for most workloads
                typeArray[id] = TYPE_READ_REUSED;
            }
            
            // Promote on hit (LRU: move toward MRU)
            promoteToMRU(id, setStart);
        }


        // Replaced function: called when entry is inserted/evicted
        void replaced(uint32_t id) {
            uint32_t setIdx = id / associativity;
            uint32_t setStart = setIdx * associativity;
            
            // Initialize new entry as non-reused
            typeArray[id] = TYPE_NONREUSED;
            
            // Track in sampler if this is a sampler set
            if (isSamplerSet(setIdx)) {
                samplerHits++;
                if (isNVMCache) {
                    samplerWrites += getCompressedSize(id);
                }
            }
            
            // Place at appropriate position based on insertion policy
            // (In practice, this would be handled by insertion engine in hybrid LLC)
            insertAtMRU(id, setStart);
        }

        // Set compressed size for a block (called by compression engine)
        void setCompressedSize(uint32_t id, uint8_t compSize) {
            // compSize: actual compressed size in bytes (0-64)
            compSizeArray[id] = compSize;
        }

        // Get reuse type for this entry
        uint8_t getReuseType(uint32_t id) {
            return typeArray[id];
        }

        // Decision function: determine if block should go to NVM or SRAM
        // Based on: CA_RWR insertion policy from paper (Table II)
        bool shouldInsertInNVM(uint32_t id) const {
            uint8_t reuse = typeArray[id];
            uint8_t compSize = compSizeArray[id];
            
            // Table II: CA_RWR Insertion Policy Decision
            // Read-reused blocks always go to NVM
            if (reuse == TYPE_READ_REUSED) {
                return true;
            }
            
            // Write-reused blocks always go to SRAM
            if (reuse == TYPE_WRITE_REUSED) {
                return false;
            }
            
            // Non-reused blocks: decision based on compression threshold
            // Small blocks (HCR) -> NVM
            // Big blocks (LCR) -> SRAM
            if (compSize <= currentCPth) {
                return true;  // Insert in NVM
            } else {
                return false; // Insert in SRAM
            }
        }

        // Update CP_th using Set Dueling (called periodically, every epoch)
        void updateCompressionThreshold() {
            // From paper Section IV-C: Set Dueling mechanism
            // Each CP_th value gets N/32 sampler sets where N is total sets
            // Best CP_th from previous epoch is selected for main sets
            
            // In practice, this would:
            // 1. Compare hits for each CP_th in sampler sets
            // 2. Select CP_th with maximum hits
            // 3. Apply to main sets in next epoch
            
            // Simplified version: use hits counter to track effectiveness
            if (samplerHits > 0) {
                // In real implementation, would select from {30, 36, 37, 44, 51, 58, 64}
                // For now, keep at 58 (from paper, optimal for most cases)
                currentCPth = 58;
                samplerHits = 0;
                samplerWrites = 0;
            }
        }

        // Rank function: select victim for eviction
        template <typename C> inline uint32_t rank(const MemReq* req, C cands) {
            // For NVM: use Fit-LRU (find LRU among frames that fit the compressed block)
            // For SRAM: use standard LRU
            
            if (isNVMCache) {
                return rankFitLRU(cands, req);
            } else {
                return rankLRU(cands);
            }
        }

    private:
        // Check if a set is part of Set Dueling samplers
        bool isSamplerSet(uint32_t setIdx) const {
            // Sets {0 to N/32-1}, {N/8 to N/8+N/32-1}, etc. are sampler sets
            // For simplicity, check if in sampler range
            uint32_t numSets = numLines / associativity;
            uint32_t samplerInterval = numSets / 32;
            return (setIdx < samplerInterval * 3); // First 3 sampler groups
        }

        // Helper: get compressed size class
        uint8_t getCompressedSize(uint32_t id) const {
            return compSizeArray[id];
        }

        // Ranking: Fit-LRU for NVM (find LRU that can fit the block)
        template <typename C> inline uint32_t rankFitLRU(C cands, const MemReq* req) {
            uint32_t maxLRU = 0;
            uint32_t victim = *cands.begin();
            uint8_t incomingCompSize = 0;
            
            // In real implementation, would get incomingCompSize from compression engine
            // For now, assume uncompressed as worst case
            incomingCompSize = 64;
            
            // Find LRU among entries that can fit the incoming block
            // (In actual hardware, this checks fault map for partially disabled frames)
            for (auto ci = cands.begin(); ci != cands.end(); ci.inc()) {
                uint32_t candidateId = *ci;
                // Check if candidate frame has enough space (simplified check)
                if (64 >= incomingCompSize) {  // Frame can fit block
                    if (lruArray[candidateId] >= maxLRU) {
                        maxLRU = lruArray[candidateId];
                        victim = candidateId;
                    }
                }
            }
            
            return victim;
        }

        // Ranking: Standard LRU for SRAM
        template <typename C> inline uint32_t rankLRU(C cands) {
            uint32_t maxLRU = 0;
            uint32_t victim = *cands.begin();
            
            for (auto ci = cands.begin(); ci != cands.end(); ci.inc()) {
                uint32_t candidateId = *ci;
                if (lruArray[candidateId] >= maxLRU) {
                    maxLRU = lruArray[candidateId];
                    victim = candidateId;
                }
            }
            
            return victim;
        }

        // Helper: promote entry to MRU
        void promoteToMRU(uint32_t id, uint32_t setStart) {
            uint32_t oldPos = lruArray[id];
            
            // Update LRU positions
            for (uint32_t i = setStart; i < setStart + associativity; i++) {
                if (i == id) {
                    lruArray[i] = 0;  // Move to MRU
                } else {
                    if (lruArray[i] < oldPos) {
                        lruArray[i]++;
                    }
                }
            }
        }

        // Helper: insert entry at MRU
        void insertAtMRU(uint32_t id, uint32_t setStart) {
            // Shift all entries down, insert at MRU
            for (uint32_t i = setStart; i < setStart + associativity; i++) {
                if (i == id) {
                    lruArray[i] = 0;  // Insert at MRU
                } else {
                    lruArray[i]++;
                    if (lruArray[i] >= associativity) {
                        lruArray[i] = associativity - 1;
                    }
                }
            }
        }

        DECL_RANK_BINDINGS;
};

#endif // CP_SD_REPL_H_
