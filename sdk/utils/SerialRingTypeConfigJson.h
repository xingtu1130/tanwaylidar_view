// Generated from serial_ring_type_config.json. Do not edit by hand.
// Regenerate: cmake -DINPUT=... -DOUTPUT=... -P sdk/cmake/EmbedSerialRingTypeJson.cmake
#pragma once

namespace tanway {

static const char kSerialRingTypeConfigJson[] = R"TW_RING_JSON(
{
  "schema_version": 1,
  "description": "雷达线束类型参数表",
  "models": {
    "LT_TW360S_16_serialPort_A2": {
      "ringTypes": {
        "0": {
          "label": "S360-10Hz-500",
          "frameRateHz": 10,
          "packetsPerFrame": 500
        },
        "2": {
          "label": "S360-5Hz-500",
          "frameRateHz": 5,
          "packetsPerFrame": 500
        },
        "6": {
          "label": "S360-5Hz-1000",
          "frameRateHz": 5,
          "packetsPerFrame": 1000
        }
      }
    },
    "LT_TW360S_24_serialPort_B": {
      "ringTypes": {
        "1": {
          "label": "S24-sglpcf-10Hz-500-v0(-8~32)",
          "frameRateHz": 10,
          "packetsPerFrame": 500,
          "verticalFOV": 0
        },
        "3": {
          "label": "S24-sglpcf-5Hz-500-v0(-8~32)",
          "frameRateHz": 5,
          "packetsPerFrame": 500,
          "verticalFOV": 0
        },
        "7": {
          "label": "S24-sglpcf-5Hz-1000-v0(-8~32)",
          "frameRateHz": 5,
          "packetsPerFrame": 1000,
          "verticalFOV": 0
        },
        "9": {
          "label": "S24-dualpcf3M-10Hz-500-v0(-8~32)",
          "frameRateHz": 10,
          "packetsPerFrame": 500,
          "verticalFOV": 0
        },
        "11": {
          "label": "S24-dualpcf3M-5Hz-500-v0(-8~32)",
          "frameRateHz": 5,
          "packetsPerFrame": 500,
          "verticalFOV": 0
        },
        "15": {
          "label": "S24-dualpcf3M-5Hz-1000-v0(-8~32)",
          "frameRateHz": 5,
          "packetsPerFrame": 1000,
          "verticalFOV": 0
        },
        "17": {
          "label": "S24-sglport6M-10Hz-500-v0(-8~32)",
          "frameRateHz": 10,
          "packetsPerFrame": 500,
          "verticalFOV": 0
        },
        "19": {
          "label": "S24-sglport6M-5Hz-500-v0(-8~32)",
          "frameRateHz": 5,
          "packetsPerFrame": 500,
          "verticalFOV": 0
        },
        "23": {
          "label": "S24-sglport6M-5Hz-1000-v0(-8~32)",
          "frameRateHz": 5,
          "packetsPerFrame": 1000,
          "verticalFOV": 0
        },
        "41": {
          "label": "S24-dualpcf4M-10Hz-500-v0(-8~32)",
          "frameRateHz": 10,
          "packetsPerFrame": 500,
          "verticalFOV": 0
        },
        "43": {
          "label": "S24-dualpcf4M-5Hz-500-v0(-8~32)",
          "frameRateHz": 5,
          "packetsPerFrame": 500,
          "verticalFOV": 0
        },
        "47": {
          "label": "S24-dualpcf4M-5Hz-1000-v0(-8~32)",
          "frameRateHz": 5,
          "packetsPerFrame": 1000,
          "verticalFOV": 0
        },
        "81": {
          "label": "S24-sglport3.125M-10Hz-500-v0(-8~32)",
          "frameRateHz": 10,
          "packetsPerFrame": 500,
          "verticalFOV": 0
        },
        "83": {
          "label": "S24-sglport3.125M-5Hz-500-v0(-8~32)",
          "frameRateHz": 5,
          "packetsPerFrame": 500,
          "verticalFOV": 0
        },
        "87": {
          "label": "S24-sglport3.125M-5Hz-1000-v0(-8~32)",
          "frameRateHz": 5,
          "packetsPerFrame": 1000,
          "verticalFOV": 0
        },
        "169": {
          "label": "S24-dualpcf4M-10Hz-500-v1(-11~29)",
          "frameRateHz": 10,
          "packetsPerFrame": 500,
          "verticalFOV": 1
        },
        "171": {
          "label": "S24-dualpcf4M-5Hz-500-v1(-11~29)",
          "frameRateHz": 5,
          "packetsPerFrame": 500,
          "verticalFOV": 1
        },
        "175": {
          "label": "S24-dualpcf4M-5Hz-1000-v1(-11~29)",
          "frameRateHz": 5,
          "packetsPerFrame": 1000,
          "verticalFOV": 1
        },
        "129": {
          "label": "S24-sglpcf-10Hz-500-v1(-11~29)",
          "frameRateHz": 10,
          "packetsPerFrame": 500,
          "verticalFOV": 1
        },
        "131": {
          "label": "S24-sglpcf-5Hz-500-v1(-11~29)",
          "frameRateHz": 5,
          "packetsPerFrame": 500,
          "verticalFOV": 1
        },
        "135": {
          "label": "S24-sglpcf-5Hz-1000-v1(-11~29)",
          "frameRateHz": 5,
          "packetsPerFrame": 1000,
          "verticalFOV": 1
        },
        "137": {
          "label": "S24-dualpcf3M-10Hz-500-v1(-11~29)",
          "frameRateHz": 10,
          "packetsPerFrame": 500,
          "verticalFOV": 1
        },
        "139": {
          "label": "S24-dualpcf3M-5Hz-500-v1(-11~29)",
          "frameRateHz": 5,
          "packetsPerFrame": 500,
          "verticalFOV": 1
        },
        "143": {
          "label": "S24-dualpcf3M-5Hz-1000-v1(-11~29)",
          "frameRateHz": 5,
          "packetsPerFrame": 1000,
          "verticalFOV": 1
        },
        "145": {
          "label": "S24-sglport6M-10Hz-500-v1(-11~29)",
          "frameRateHz": 10,
          "packetsPerFrame": 500,
          "verticalFOV": 1
        },
        "147": {
          "label": "S24-sglport6M-5Hz-500-v1(-11~29)",
          "frameRateHz": 5,
          "packetsPerFrame": 500,
          "verticalFOV": 1
        },
        "151": {
          "label": "S24-sglport6M-5Hz-1000-v1(-11~29)",
          "frameRateHz": 5,
          "packetsPerFrame": 1000,
          "verticalFOV": 1
        },
        "209": {
          "label": "S24-sglport3.125M-10Hz-500-v1(-11~29)",
          "frameRateHz": 10,
          "packetsPerFrame": 500,
          "verticalFOV": 1
        },
        "211": {
          "label": "S24-sglport3.125M-5Hz-500-v1(-11~29)",
          "frameRateHz": 5,
          "packetsPerFrame": 500,
          "verticalFOV": 1
        },
        "215": {
          "label": "S24-sglport3.125M-5Hz-1000-v1(-11~29)",
          "frameRateHz": 5,
          "packetsPerFrame": 1000,
          "verticalFOV": 1
        }
      }
    }
  }
}

)TW_RING_JSON";

}  // namespace tanway
