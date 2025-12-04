#ifndef XPTP_REPL_H_
#define XPTP_REPL_H_

#include "repl_policies.h"

// Extended Page Table Prioritization (xPTP) for L2 Cache
// Based on: "Instruction-Aware Cooperative TLB and Cache Replacement Policies" (ASPLOS 2025)
// 
// xPTP amplifies the benefits of iTP by:
// 1. Prioritizing cache blocks containing data PTEs (Page Table Entries)
// 2. Using alternative LRU victim selection to avoid evicting data PTEs
// 3. Working cooperatively with iTP to reduce data page walk latency
//
// The policy works by finding an alternative victim that is not a data PTE
// when the standard LRU victim would be a data PTE, if the alternative victim
// is within K positions of the LRU position.

class xPTPReplPolicy : public ReplPolicy {
    protected:
        // Member variables
        uint32_t* lruArray;        // LRU recency stack position for each entry
        uint8_t* typeArray;        // Type bit: 0 = not data PTE, 1 = data PTE
        uint32_t numLines;         // Number of cache lines
        uint32_t associativity;    // Set associativity
        
        // Configuration parameter from the paper
        static const uint32_t K = 8;  // Threshold for alternative victim selection
        
        // Type definitions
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
        explicit xPTPReplPolicy(uint32_t _numLines, uint32_t _associativity = 8) 
            : numLines(_numLines), associativity(_associativity),
              xptpEnabled(true), stlbMissCount(0), instructionCount(0) {
            
            lruArray = gm_calloc<uint32_t>(numLines);
            typeArray = gm_calloc<uint8_t>(numLines);
            
            // Initialize all entries
            for (uint32_t i = 0; i < numLines; i++) {
                lruArray[i] = i % associativity;      // Initialize LRU positions
                typeArray[i] = TYPE_NON_DATA_PTE;     // Default to non-PTE
            }
        }

        // Destructor
        ~xPTPReplPolicy() {
            gm_free(lruArray);
            gm_free(typeArray);
        }

        // Update function: called on cache hit
        void update(uint32_t id, const MemReq* req) {
            // Standard LRU promotion to MRU position
            promoteToMRU(id);
        }

        // Replaced function: called when a new entry is inserted
        void replaced(uint32_t id) {
            // Standard LRU insertion at MRU position
            // Type will be set by setType() based on the incoming block
            promoteToMRU(id);
        }

        // Set the type for an entry (called by external logic)
        void setType(uint32_t id, bool isDataPTE) {
            typeArray[id] = isDataPTE ? TYPE_DATA_PTE : TYPE_NON_DATA_PTE;
        }

        // Update STLB miss tracking for phase adaptability
        void updateSTLBStats(bool isSTLBMiss) {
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

        // Rank function: select victim for eviction using xPTP policy
        template <typename C> inline uint32_t rank(const MemReq* req, C cands) {
            // If xPTP is disabled due to low STLB pressure, use standard LRU
            if (!xptpEnabled) {
                return rankLRU(cands);
            }
            
            // xPTP eviction algorithm (Figure 6 in the paper):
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

    private:
        // Helper function: standard LRU victim selection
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

        // Helper function: promote entry to MRU position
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

#endif // XPTP_REPL_H_
