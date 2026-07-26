// MCAP implementation file
// This file provides the implementation for the header-only MCAP library.
// MCAP_IMPLEMENTATION must be defined in exactly one translation unit.

// Include compression library headers BEFORE mcap headers
// These are required for MCAP's compression support
#include <lz4.h>
#include <lz4frame.h>
#include <zstd.h>

#define MCAP_IMPLEMENTATION
#include <mcap/writer.hpp>
#include <mcap/reader.hpp>
