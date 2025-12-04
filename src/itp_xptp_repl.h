#ifndef ITP_XPTP_REPL_H_
#define ITP_XPTP_REPL_H_

#include "repl_policies.h"

// Combined iTP+xPTP: Instruction-Aware Cooperative TLB and Cache Replacement
// Based on: "Instruction-Aware Cooperative TLB and Cache Replacement Policies" (ASPLOS 2025)
// 
// This is a unified cooperative replacement policy that combines:
// - iTP (Instruction Translation Prioritization) for STLB
// - xPTP (Extended Page Table Prioritization) for L2 Cache
//
// The policy automatically detects which cache level it's applied to and
// uses the appropriate algorithm (iTP for STLB, xPTP for L2)

class iTPxPTPReplPolicy : public ReplPolicy {
    protected:
        // Common member variables
        uint32_t* lruArray;        // LRU recency stack position for each entry
        uint8_t* typeArray;        // Type bit (meaning differs by level)
        uint32_t numLines;         // Number of cache lines
        uint32_t associativity;    // Set associativity
        
        // Policy type detection
        bool isSTLB;               // True if applied to STLB, false if applied to L2
        
        // ===== iTP-specific members (for STLB) =====
        uint8_t* freqArray;        // 3-bit frequency counter for instruction translations
        
        // iTP configuration parameters (from paper)
        static const uint32_t FREQ_MAX = 7;        // 3-bit counter: max value = 2^3 - 1 = 7
        static const uint32_t N = 4;               // Distance from MRU for new instruction insertions
        static const uint32_t M = 8;               // Distance from LRU for data promotion
        
        // iTP type definitions (for STLB entries)
        static const uint8_t TYPE_INSTRUCTION = 0;
        static const uint8_t TYPE_DATA = 1;
        
        // ===== xPTP-specific members (for L2 Cache) =====
        
        // xPTP configuration parameter (from paper)
        static const uint32_t K = 8;               // Threshold for alternative victim selection
        
        // xPTP type definitions (for L2 cache blocks)
        static const uint8_t TYPE_NON_DATA_PTE = 0;
        static const uint8_t TYPE_DATA_PTE = 1;
        
        // Phase adaptability - STLB MPKI threshold
        bool xptpEnabled;
        uint64_t stlbMissCount;
        uint64_t instructionCount;
        static const uint64_t EVAL_INTERVAL = 1000;  // Evaluate every 1000 instructions
        static const uint32_t MPKI_THRESHOLD = 1;    // Enable xPTP if STLB MPKI > 1.0

    public:
        // Constructor
        // _isSTLB: true for STLB, false for L2 Cache
        explicit iTPxPTPReplPolicy(uint32_t _numLines, uint32_t _associativity = 12, bool _isSTLB = true) 
            : numLines(_numLines), associativity(_associativity), isSTLB(_isSTLB),
              xptpEnabled(true), stlbMissCount(0), instructionCount(0) {
            
            // Allocate common arrays
            lruArray = gm_calloc<uint32_t>(numLines);
            typeArray = gm_calloc<uint8_t>(numLines);
            
            // Initialize LRU array
            for (uint32_t i = 0; i < numLines; i++) {
                lruArray[i] = i % associativity;  // Initialize LRU positions
                typeArray[i] = isSTLB ? TYPE_DATA : TYPE_NON_DATA_PTE;
            }
            
            // Allocate iTP-specific arrays only for STLB
            if (isSTLB) {
                freqArray = gm_calloc<uint8_t>(numLines);
                for (uint32_t i = 0; i < numLines; i++) {
                    freqArray[i] = 0;  // Initialize frequency to 0
                }
            } else {
                freqArray = nullptr;  // Not needed for L2
            }
        }

        // Destructor
        ~iTPxPTPReplPolicy() {
            gm_free(lruArray);
            gm_free(typeArray);
            if (freqArray) gm_free(freqArray);
        }

        // Update function: called on cache/TLB hit
        void update(uint32_t id, const MemReq* req) {
            if (isSTLB) {
                // iTP promotion policy for STLB
                updateITP(id, req);
            } else {
                // xPTP promotion policy for L2 (standard LRU)
                updateXPTP(id, req);
            }
        }

        // Replaced function: called when a new entry is inserted
        void replaced(uint32_t id) {
            if (isSTLB) {
                // iTP insertion policy for STLB
                replacedITP(id);
            } else {
                // xPTP insertion policy for L2 (standard LRU)
                replacedXPTP(id);
            }
        }

        // Set the type for an entry (called by external logic)
        // For STLB: isSpecialType = true means instruction translation
        // For L2: isSpecialType = true means data PTE
        void setType(uint32_t id, bool isSpecialType) {
            if (isSTLB) {
                // For STLB: 0 = instruction, 1 = data
                typeArray[id] = isSpecialType ? TYPE_INSTRUCTION : TYPE_DATA;
            } else {
                // For L2: 1 = data PTE, 0 = non-data-PTE
                typeArray[id] = isSpecialType ? TYPE_DATA_PTE : TYPE_NON_DATA_PTE;
            }
        }

        // Update STLB statistics for xPTP phase adaptability
        // Only used when this policy is applied to L2 cache
        void updateSTLBStats(bool isSTLBMiss) {
            if (isSTLB) return;  // Only relevant for L2
            
            instructionCount++;
            if (isSTLBMiss) {
                stlbMissCount++;
            }
            
            // Periodically evaluate whether to enable/disable xPTP
            if (instructionCount >= EVAL_INTERVAL) {
                // Calculate MPKI (misses per thousand instructions)
                uint64_t mpki = (stlbMissCount * 1000) / instructionCount;
                
                // Enable xPTP if STLB MPKI exceeds threshold
                xptpEnabled = (mpki > MPKI_THRESHOLD);
                
                // Reset counters
                stlbMissCount = 0;
                instructionCount = 0;
            }
        }

        // Rank function: select victim for eviction
        template <typename C> inline uint32_t rank(const MemReq* req, C cands) {
            if (isSTLB) {
                // iTP eviction: always LRU (insertion/promotion handle prioritization)
                return rankITP(cands);
            } else {
                // xPTP eviction: alternative LRU to protect data PTEs
                return rankXPTP(cands);
            }
        }

    private:
        // ==================== iTP Implementation (for STLB) ====================
        
        void updateITP(uint32_t id, const MemReq* req) {
            uint32_t setIdx = id / associativity;
            uint32_t setStart = setIdx * associativity;
            
            // Apply iTP promotion policy based on stored type
            if (typeArray[id] == TYPE_INSTRUCTION) {
                // Instruction translation hit - check frequency counter
                if (freqArray[id] >= FREQ_MAX) {
                    // Saturated counter - promote to MRU position (position 0)
                    promoteToPosition(id, setStart, 0);
                } else {
                    // Not saturated - promote to MRU - N position
                    uint32_t targetPos = (N < associativity) ? N : associativity - 1;
                    promoteToPosition(id, setStart, targetPos);
                    
                    // Increment frequency counter
                    freqArray[id]++;
                }
            } else {
                // Data translation hit - promote to LRU + M position
                uint32_t targetPos = associativity - 1 - M;
                if (targetPos >= associativity) targetPos = 0;  // Bounds check
                promoteToPosition(id, setStart, targetPos);
            }
        }
        
        void replacedITP(uint32_t id) {
            uint32_t setIdx = id / associativity;
            uint32_t setStart = setIdx * associativity;
            
            if (typeArray[id] == TYPE_INSTRUCTION) {
                // Instruction translation insertion - insert at MRU - N position
                uint32_t targetPos = (N < associativity) ? N : associativity - 1;
                insertAtPosition(id, setStart, targetPos);
                
                // Reset frequency counter for new instruction translation
                freqArray[id] = 0;
            } else {
                // Data translation insertion - insert at LRU position
                insertAtPosition(id, setStart, associativity - 1);
                
                // Frequency counter not used for data translations
                freqArray[id] = 0;
            }
        }
        
        template <typename C> inline uint32_t rankITP(C cands) {
            // Standard LRU eviction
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
        
        // ==================== xPTP Implementation (for L2 Cache) ====================
        
        void updateXPTP(uint32_t id, const MemReq* req) {
            // Standard LRU promotion to MRU position
            promoteToMRU(id);
        }
        
        void replacedXPTP(uint32_t id) {
            // Standard LRU insertion at MRU position
            promoteToMRU(id);
        }
        
        template <typename C> inline uint32_t rankXPTP(C cands) {
            // If xPTP is disabled due to low STLB pressure, use standard LRU
            if (!xptpEnabled) {
                return rankLRU(cands);
            }
            
            // xPTP eviction algorithm:
            // a) Find LRU victim
            // b) Find alternative LRU victim (ALTLRU) - LRU among non-data-PTE blocks
            // c) If LRUpos - ALTLRUpos <= K, select ALTLRU, otherwise select LRU
            
            uint32_t lruVictim = 0;
            uint32_t lruPos = 0;
            uint32_t altlruVictim = 0;
            uint32_t altlruPos = 0;
            bool foundAltLRU = false;
            
            // Find LRU victim (standard)
            for (auto ci = cands.begin(); ci != cands.end(); ci.inc()) {
                uint32_t candidateId = *ci;
                if (lruArray[candidateId] >= lruPos) {
                    lruPos = lruArray[candidateId];
                    lruVictim = candidateId;
                }
            }
            
            // Find alternative LRU victim (excluding data PTEs)
            for (auto ci = cands.begin(); ci != cands.end(); ci.inc()) {
                uint32_t candidateId = *ci;
                
                // Skip data PTE blocks
                if (typeArray[candidateId] == TYPE_DATA_PTE) {
                    continue;
                }
                
                if (!foundAltLRU || lruArray[candidateId] >= altlruPos) {
                    altlruPos = lruArray[candidateId];
                    altlruVictim = candidateId;
                    foundAltLRU = true;
                }
            }
            
            // Decision logic: select ALTLRU if it's within K positions of LRU
            if (foundAltLRU && (lruPos - altlruPos <= K)) {
                return altlruVictim;  // Protect data PTEs
            } else {
                return lruVictim;     // Use standard LRU victim
            }
        }
        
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
        
        // ==================== Helper Functions (Shared) ====================
        
        void promoteToPosition(uint32_t id, uint32_t setStart, uint32_t targetPos) {
            uint32_t oldPos = lruArray[id];
            
            if (oldPos == targetPos) {
                return;  // Already at target position
            }
            
            // Update all entries in the set
            for (uint32_t i = setStart; i < setStart + associativity; i++) {
                if (i == id) {
                    lruArray[i] = targetPos;
                } else {
                    if (oldPos < targetPos) {
                        // Moving towards LRU - shift entries between old and target down
                        if (lruArray[i] > oldPos && lruArray[i] <= targetPos) {
                            lruArray[i]--;
                        }
                    } else {
                        // Moving towards MRU - shift entries between target and old up
                        if (lruArray[i] >= targetPos && lruArray[i] < oldPos) {
                            lruArray[i]++;
                        }
                    }
                }
            }
        }
        
        void insertAtPosition(uint32_t id, uint32_t setStart, uint32_t targetPos) {
            // Shift all entries at targetPos and higher down by 1
            for (uint32_t i = setStart; i < setStart + associativity; i++) {
                if (i == id) {
                    lruArray[i] = targetPos;
                } else {
                    if (lruArray[i] >= targetPos) {
                        lruArray[i]++;
                        if (lruArray[i] >= associativity) {
                            lruArray[i] = associativity - 1;
                        }
                    }
                }
            }
        }
        
        void promoteToMRU(uint32_t id) {
            uint32_t setIdx = id / associativity;
            uint32_t setStart = setIdx * associativity;
            uint32_t oldPos = lruArray[id];
            
            // Update LRU positions for all entries in the set
            for (uint32_t i = setStart; i < setStart + associativity; i++) {
                if (i == id) {
                    lruArray[i] = 0;  // Move to MRU position
                } else {
                    // Shift entries that were more recent down by 1
                    if (lruArray[i] < oldPos) {
                        lruArray[i]++;
                    }
                }
            }
        }

        DECL_RANK_BINDINGS;
};

#endif // ITP_XPTP_REPL_H_
