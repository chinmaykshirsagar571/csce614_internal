#ifndef ITP_REPL_H_
#define ITP_REPL_H_

#include "repl_policies.h"

// Instruction Translation Prioritization (iTP) for STLB
// Based on: "Instruction-Aware Cooperative TLB and Cache Replacement Policies" (ASPLOS 2025)
// 
// iTP maximizes instruction hits in the STLB by:
// 1. Prioritizing instruction translations over data translations
// 2. Using frequency counters to identify frequently-accessed instruction translations
// 3. Smart insertion and promotion policies based on translation type

class iTPReplPolicy : public ReplPolicy {
    protected:
        // Member variables
        uint32_t* lruArray;        // LRU recency stack position for each entry
        uint8_t* typeArray;        // Type bit: 0 = instruction translation, 1 = data translation
        uint8_t* freqArray;        // 3-bit frequency counter for instruction translations
        uint32_t numLines;         // Number of cache lines (STLB entries)
        uint32_t associativity;    // Set associativity
        
        // Configuration parameters from the paper
        static const uint32_t FREQ_MAX = 7;        // 3-bit counter: max value = 2^3 - 1 = 7
        static const uint32_t N = 4;               // Distance from MRU for new instruction insertions
        static const uint32_t M = 8;               // Distance from LRU for data promotion
        
        // Type definitions
        static const uint8_t TYPE_INSTRUCTION = 0;
        static const uint8_t TYPE_DATA = 1;

    public:
        // Constructor
        explicit iTPReplPolicy(uint32_t _numLines, uint32_t _associativity = 12) 
            : numLines(_numLines), associativity(_associativity) {
            
            lruArray = gm_calloc<uint32_t>(numLines);
            typeArray = gm_calloc<uint8_t>(numLines);
            freqArray = gm_calloc<uint8_t>(numLines);
            
            // Initialize all entries
            for (uint32_t i = 0; i < numLines; i++) {
                lruArray[i] = i % associativity;  // Initialize LRU positions
                typeArray[i] = TYPE_DATA;         // Default to data type
                freqArray[i] = 0;                 // Initialize frequency to 0
            }
        }

        // Destructor
        ~iTPReplPolicy() {
            gm_free(lruArray);
            gm_free(typeArray);
            gm_free(freqArray);
        }

        // Update function: called on cache hit
        void update(uint32_t id, const MemReq* req) {
            // Get the set index for this line
            uint32_t setIdx = id / associativity;
            uint32_t setStart = setIdx * associativity;
            
            // Determine if this is an instruction or data access
            //bool isInstruction = (req->flags & MemReq::IFETCH);
            
            // Apply iTP promotion policy based on type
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

        // Replaced function: called when a new entry is inserted
        void replaced(uint32_t id) {
            // Get the set index for this line
            uint32_t setIdx = id / associativity;
            uint32_t setStart = setIdx * associativity;
            
            // Determine type from the incoming request
            // Note: This will be set properly by the caller based on the miss type
            // For now, we'll handle the insertion positioning
            
            if (typeArray[id] == TYPE_INSTRUCTION) {
                // Instruction translation insertion
                // Insert at MRU - N position
                uint32_t targetPos = (N < associativity) ? N : associativity - 1;
                insertAtPosition(id, setStart, targetPos);
                
                // Reset frequency counter for new instruction translation
                freqArray[id] = 0;
            } else {
                // Data translation insertion
                // Insert at LRU position (highest eviction priority)
                insertAtPosition(id, setStart, associativity - 1);
                
                // Frequency counter not used for data translations
                freqArray[id] = 0;
            }
        }

        // Set the type for an entry (called by external logic based on miss type)
        void setType(uint32_t id, bool isInstruction) {
            typeArray[id] = isInstruction ? TYPE_INSTRUCTION : TYPE_DATA;
        }

        // Rank function: select victim for eviction
        template <typename C> inline uint32_t rank(const MemReq* req, C cands) {
            // iTP eviction policy: always evict the LRU entry
            // The insertion/promotion policies already prioritize instructions
            
            uint32_t maxLRU = 0;
            uint32_t victim = *cands.begin();
            
            // Find the entry with maximum LRU value (least recently used)
            for (auto ci = cands.begin(); ci != cands.end(); ci.inc()) {
                uint32_t candidateId = *ci;
                if (lruArray[candidateId] >= maxLRU) {
                    maxLRU = lruArray[candidateId];
                    victim = candidateId;
                }
            }
            
            return victim;
        }

    private:
        // Helper function: promote entry to a specific position in LRU stack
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

        // Helper function: insert entry at a specific position in LRU stack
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

        DECL_RANK_BINDINGS;
};

#endif // ITP_REPL_H_
