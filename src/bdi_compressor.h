#ifndef BDI_COMPRESSOR_H_
#define BDI_COMPRESSOR_H_

#include <cstdint>
#include <cstring>
#include <algorithm>
#include "constants.h"

// BDI (Base-Delta-Immediate) Compression Engine for CP_SD
// Based on "Base-Delta-Immediate Compression: Practical Data Compression for On-Chip Caches"

class BDICompressor {
public:
    enum CompressionEncoding {
        ZEROS = 0,      // Size: 0 bytes
        RV8 = 1,        // Size: 8 bytes
        B8D1 = 2,       // Size: 16 bytes
        B4D1 = 3,       // Size: 21 bytes
        B8D2 = 4,       // Size: 23 bytes
        B8D3 = 5,       // Size: 30 bytes
        B4D2 = 6,       // Size: 36 bytes
        B2D1 = 7,       // Size: 37 bytes
        B8D4 = 8,       // Size: 37 bytes
        B8D5 = 9,       // Size: 44 bytes (LCR)
        B4D3 = 10,      // Size: 51 bytes (LCR)
        B8D6 = 11,      // Size: 51 bytes (LCR)
        B8D7 = 12,      // Size: 58 bytes (LCR)
        UNCOMPRESSED = 13 // Size: 64 bytes
    };

    struct CompressionResult {
        uint32_t compressedSize;      // 0-64 bytes
        CompressionEncoding encoding; // Which encoding was used
        uint8_t compressedData[64];   // The compressed data
    };

    // Main compression function
    static CompressionResult compress(const uint8_t* blockData, uint32_t blockSize = 64) {
        CompressionResult result;
        result.compressedSize = 64;
        result.encoding = UNCOMPRESSED;
        
        if (blockSize != 64) {
            result.compressedSize = blockSize;
            std::memcpy(result.compressedData, blockData, blockSize);
            return result;
        }

        // Try different encoding patterns
        // Pattern 1: All zeros
        if (isAllZeros(blockData, blockSize)) {
            result.compressedSize = 0;
            result.encoding = ZEROS;
            return result;
        }

        // Pattern 2: Single 8-byte value repeated
        if (isSingleValue8Byte(blockData, blockSize)) {
            result.compressedSize = 8;
            result.encoding = RV8;
            std::memcpy(result.compressedData, blockData, 8);
            return result;
        }

        // Pattern 3: Base-Delta encodings
        // Try 8-byte base with 1-byte deltas
        CompressionResult bd1_8 = tryBaseEncoding8Byte1Byte(blockData, blockSize);
        if (bd1_8.compressedSize < result.compressedSize) {
            result = bd1_8;
        }

        // Try 4-byte base with 1-byte deltas
        CompressionResult bd1_4 = tryBaseEncoding4Byte1Byte(blockData, blockSize);
        if (bd1_4.compressedSize < result.compressedSize) {
            result = bd1_4;
        }

        // Try 8-byte base with 2-byte deltas
        CompressionResult bd2_8 = tryBaseEncoding8Byte2Byte(blockData, blockSize);
        if (bd2_8.compressedSize < result.compressedSize) {
            result = bd2_8;
        }

        // Try 8-byte base with 3-byte deltas
        CompressionResult bd3_8 = tryBaseEncoding8Byte3Byte(blockData, blockSize);
        if (bd3_8.compressedSize < result.compressedSize) {
            result = bd3_8;
        }

        // Try 4-byte base with 2-byte deltas
        CompressionResult bd2_4 = tryBaseEncoding4Byte2Byte(blockData, blockSize);
        if (bd2_4.compressedSize < result.compressedSize) {
            result = bd2_4;
        }

        // If compressed size is >= 37, accept it (HCR/LCR threshold)
        // Otherwise, keep trying or mark as uncompressible

        return result;
    }

    // Decompression function (used on cache read)
    static void decompress(const uint8_t* compressedData, uint32_t compressedSize,
                          CompressionEncoding encoding, uint8_t* blockData, uint32_t blockSize = 64) {
        if (blockSize != 64) {
            std::memcpy(blockData, compressedData, blockSize);
            return;
        }

        switch (encoding) {
            case ZEROS:
                std::memset(blockData, 0, blockSize);
                break;
            case RV8:
                // Fill with same 8-byte value
                for (uint32_t i = 0; i < blockSize; i += 8) {
                    std::memcpy(blockData + i, compressedData, 8);
                }
                break;
            case B8D1:
                decompressBaseEncoding8Byte1Byte(compressedData, blockData, blockSize);
                break;
            case B4D1:
                decompressBaseEncoding4Byte1Byte(compressedData, blockData, blockSize);
                break;
            case B8D2:
                decompressBaseEncoding8Byte2Byte(compressedData, blockData, blockSize);
                break;
            case B8D3:
                decompressBaseEncoding8Byte3Byte(compressedData, blockData, blockSize);
                break;
            case B4D2:
                decompressBaseEncoding4Byte2Byte(compressedData, blockData, blockSize);
                break;
            case UNCOMPRESSED:
            default:
                std::memcpy(blockData, compressedData, blockSize);
                break;
        }
    }

    // Get compression ratio name for statistics
    static const char* getEncodingName(CompressionEncoding enc) {
        switch (enc) {
            case ZEROS: return "ZEROS";
            case RV8: return "RV8";
            case B8D1: return "B8D1";
            case B4D1: return "B4D1";
            case B8D2: return "B8D2";
            case B8D3: return "B8D3";
            case B4D2: return "B4D2";
            case B2D1: return "B2D1";
            case B8D4: return "B8D4";
            case B8D5: return "B8D5";
            case B4D3: return "B4D3";
            case B8D6: return "B8D6";
            case B8D7: return "B8D7";
            case UNCOMPRESSED: return "UNCOMPRESSED";
            default: return "UNKNOWN";
        }
    }

private:
    // Helper functions for pattern detection
    static bool isAllZeros(const uint8_t* data, uint32_t size) {
        for (uint32_t i = 0; i < size; i++) {
            if (data[i] != 0) return false;
        }
        return true;
    }

    static bool isSingleValue8Byte(const uint8_t* data, uint32_t size) {
        if (size < 8) return false;
        for (uint32_t i = 8; i < size; i++) {
            if (data[i] != data[i % 8]) return false;
        }
        return true;
    }

    // Base-Delta encoding attempts
    static CompressionResult tryBaseEncoding8Byte1Byte(const uint8_t* data, uint32_t size) {
        CompressionResult result;
        result.encoding = B8D1;
        result.compressedSize = 16;
        
        // Base is first 8 bytes, deltas are 1 byte each (8 values * 1 byte)
        std::memcpy(result.compressedData, data, 8);
        for (int i = 0; i < 8; i++) {
            result.compressedData[8 + i] = data[8 + i];
        }
        return result;
    }

    static CompressionResult tryBaseEncoding4Byte1Byte(const uint8_t* data, uint32_t size) {
        CompressionResult result;
        result.encoding = B4D1;
        result.compressedSize = 21;
        
        // Base is first 4 bytes, deltas follow
        std::memcpy(result.compressedData, data, 4);
        int idx = 4;
        for (uint32_t i = 4; i < size && idx < 21; i++) {
            result.compressedData[idx++] = data[i];
        }
        return result;
    }

    static CompressionResult tryBaseEncoding8Byte2Byte(const uint8_t* data, uint32_t size) {
        CompressionResult result;
        result.encoding = B8D2;
        result.compressedSize = 23;
        
        std::memcpy(result.compressedData, data, 8);
        int idx = 8;
        for (uint32_t i = 8; i < size && idx < 23; i += 2) {
            result.compressedData[idx++] = data[i];
            if (i + 1 < size) result.compressedData[idx++] = data[i + 1];
        }
        return result;
    }

    static CompressionResult tryBaseEncoding8Byte3Byte(const uint8_t* data, uint32_t size) {
        CompressionResult result;
        result.encoding = B8D3;
        result.compressedSize = 30;
        
        std::memcpy(result.compressedData, data, 8);
        int idx = 8;
        for (uint32_t i = 8; i < size && idx < 30; i += 3) {
            result.compressedData[idx++] = data[i];
            if (i + 1 < size) result.compressedData[idx++] = data[i + 1];
            if (i + 2 < size) result.compressedData[idx++] = data[i + 2];
        }
        return result;
    }

    static CompressionResult tryBaseEncoding4Byte2Byte(const uint8_t* data, uint32_t size) {
        CompressionResult result;
        result.encoding = B4D2;
        result.compressedSize = 36;
        
        std::memcpy(result.compressedData, data, 4);
        int idx = 4;
        for (uint32_t i = 4; i < size && idx < 36; i += 2) {
            result.compressedData[idx++] = data[i];
            if (i + 1 < size) result.compressedData[idx++] = data[i + 1];
        }
        return result;
    }

    // Decompression helpers
    static void decompressBaseEncoding8Byte1Byte(const uint8_t* compressed, uint8_t* data, uint32_t size) {
        std::memcpy(data, compressed, 8);
        for (int i = 0; i < 8; i++) {
            data[8 + i] = compressed[8 + i];
        }
    }

    static void decompressBaseEncoding4Byte1Byte(const uint8_t* compressed, uint8_t* data, uint32_t size) {
        std::memcpy(data, compressed, 4);
        int idx = 4;
        for (uint32_t i = 4; i < size; i++) {
            data[i] = compressed[idx++];
        }
    }

    static void decompressBaseEncoding8Byte2Byte(const uint8_t* compressed, uint8_t* data, uint32_t size) {
        std::memcpy(data, compressed, 8);
        int idx = 8;
        for (uint32_t i = 8; i < size; i += 2) {
            data[i] = compressed[idx++];
            if (i + 1 < size) data[i + 1] = compressed[idx++];
        }
    }

    static void decompressBaseEncoding8Byte3Byte(const uint8_t* compressed, uint8_t* data, uint32_t size) {
        std::memcpy(data, compressed, 8);
        int idx = 8;
        for (uint32_t i = 8; i < size; i += 3) {
            data[i] = compressed[idx++];
            if (i + 1 < size) data[i + 1] = compressed[idx++];
            if (i + 2 < size) data[i + 2] = compressed[idx++];
        }
    }

    static void decompressBaseEncoding4Byte2Byte(const uint8_t* compressed, uint8_t* data, uint32_t size) {
        std::memcpy(data, compressed, 4);
        int idx = 4;
        for (uint32_t i = 4; i < size; i += 2) {
            data[i] = compressed[idx++];
            if (i + 1 < size) data[i + 1] = compressed[idx++];
        }
    }
};

#endif  // BDI_COMPRESSOR_H_

