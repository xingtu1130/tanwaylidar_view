# Generate SerialRingTypeConfigJson.h from serial_ring_type_config.json.
# Usage:
#   cmake -DINPUT=/path/to/serial_ring_type_config.json \
#         -DOUTPUT=/path/to/SerialRingTypeConfigJson.h \
#         -P EmbedSerialRingTypeJson.cmake

if(NOT INPUT OR NOT OUTPUT)
  message(FATAL_ERROR "EmbedSerialRingTypeJson.cmake requires -DINPUT= and -DOUTPUT=")
endif()

file(READ "${INPUT}" _json)

set(_hdr "// Generated from serial_ring_type_config.json. Do not edit by hand.\n")
set(_hdr "${_hdr}// Regenerate: cmake -DINPUT=... -DOUTPUT=... -P sdk/cmake/EmbedSerialRingTypeJson.cmake\n")
set(_hdr "${_hdr}#pragma once\n\n")
set(_hdr "${_hdr}namespace tanway {\n\n")
set(_hdr "${_hdr}static const char kSerialRingTypeConfigJson[] = R\"TW_RING_JSON(\n")
set(_hdr "${_hdr}${_json}\n")
set(_hdr "${_hdr})TW_RING_JSON\";\n\n")
set(_hdr "${_hdr}}  // namespace tanway\n")

file(WRITE "${OUTPUT}" "${_hdr}")
