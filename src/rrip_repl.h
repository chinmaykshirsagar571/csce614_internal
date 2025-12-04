#ifndef RRIP_REPL_H_
#define RRIP_REPL_H_

#include "repl_policies.h"

// Static RRIP
class SRRIPReplPolicy : public ReplPolicy {
    protected:
        // add class member variables here
	uint32_t* rrpvArray;
	uint32_t rpvMax;
	uint32_t numLines;

    public:
        // add member methods here, refer to repl_policies.h
	// Constructor: 
	explicit SRRIPReplPolicy(uint32_t _numLines, uint32_t _rpvMax) 
            : rpvMax(_rpvMax), numLines(_numLines) { 
            rrpvArray = gm_calloc<uint32_t>(numLines);
            for (uint32_t i = 0; i < numLines; i++) {
                rrpvArray[i] = rpvMax;  
	    }
        }
	// Destructor: 
	~SRRIPReplPolicy() {
            gm_free(rrpvArray);
        }
	// Update member function: 
	void update(uint32_t id, const MemReq* req) {
            rrpvArray[id] = 0;
        }
	// Replaced Member function: 
	void replaced(uint32_t id) { 
            rrpvArray[id] = rpvMax - 1;  // 3 - 1 = 2 for 2-bit SRRIP
        }	
	// Rank Member function: 
        template <typename C> inline uint32_t rank(const MemReq* req, C cands) {
            // SRRIP victim selection algorithm:
            // 1. Search for first block with RRPV = rpvMax (distant re-reference)
            // 2. If none found, increment all RRPVs and repeat
            
            while (true) {
                // Search for a victim with RRPV = rpvMax (distant re-reference)
                for (auto ci = cands.begin(); ci != cands.end(); ci.inc()) {
                    uint32_t candidateId = *ci;
                    
                    // Check if this candidate has distant re-reference prediction
                    if (rrpvArray[candidateId] == rpvMax) {
                        return candidateId;  // Found victim
                    }
                }
                
                // No block with rpvMax found, increment (age) all RRPVs in the set
                // This implements the aging mechanism
                for (auto ci = cands.begin(); ci != cands.end(); ci.inc()) {
                    uint32_t candidateId = *ci;
                    
                    // Increment RRPV (aging), but don't exceed rpvMax
                    if (rrpvArray[candidateId] < rpvMax) {
                        rrpvArray[candidateId]++;
                    }
                }
                
                // After incrementing, at least one block will have RRPV = rpvMax
                // Loop will find it in next iteration
            }
        }
	 

        DECL_RANK_BINDINGS;
};
#endif // RRIP_REPL_H_
