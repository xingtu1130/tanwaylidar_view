#pragma once

#include "PackageList.h"
#include "utils.h"

#include <cstdint>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace tanway {

// 对应 bin 文件中存储的结构
#pragma pack(push, 1)
struct BinPacketMeta {
  uint32_t t_sec;
  uint32_t t_usec;
  uint64_t frameIndex;
  uint32_t m_length;
};
#pragma pack(pop)

class PcapConverter {
public:
  // 核心转换函数
  static bool Convert(const std::string &binPath, const std::string &pcapPath) {
    std::ifstream binFile(binPath, std::ios::binary);
    if (!binFile.is_open()) {
      std::cerr << "Cannot open bin file: " << binPath << std::endl;
      return false;
    }

    std::ofstream pcapFile(pcapPath, std::ios::binary | std::ios::trunc);
    if (!pcapFile.is_open()) {
      std::cerr << "Cannot create pcap file: " << pcapPath << std::endl;
      return false;
    }

    Pcap_FileHeader globalHeader;
    pcapFile.write(reinterpret_cast<const char *>(&globalHeader),
                   sizeof(globalHeader));

    BinPacketMeta meta;
    std::vector<char> payload;
    size_t count = 0;

    while (
      binFile.read(reinterpret_cast<char *>(&meta), sizeof(BinPacketMeta))) {
      payload.resize(meta.m_length);
      if (!binFile.read(payload.data(), meta.m_length)) {
        break;
      }

      WritePcapPacket(pcapFile, meta, payload);
      ++count;
      if (count % 5000 == 0) {
        UnifiedLog("DEBUG",
                   "Converted " + std::to_string(count) + "packets...");
      }
    }

    UnifiedLog("TW_INFO", "Successfully converted  " + std::to_string(count) + "packets to" + pcapPath);
    binFile.close();
    pcapFile.close();
    return true;
  }

  // 将 BIN 文件转换为同名 .pcap
  static void ConvertCurrentBinToPcap(const std::string binPath) {
    if (binPath.empty()) {
      UnifiedLog("TW_ERR", "No bin file path recorded, skipping conversion.");
      return;
    }

    std::string outputPcap = binPath;
    const size_t lastDot = outputPcap.find_last_of('.');
    if (lastDot != std::string::npos) {
      outputPcap = outputPcap.substr(0, lastDot) + ".pcap";
    } else {
      outputPcap += ".pcap";
    }

    if (Convert(binPath, outputPcap)) {
      UnifiedLog("TW_INFO", "PCAP Conversion Done!");
    } else {
      UnifiedLog("TW_ERR", "PCAP Conversion Failed!");
    }
  }

private:
  static void WritePcapPacket(std::ofstream &out, const BinPacketMeta &meta,
                              const std::vector<char> &data) {
    Pcap_PktHdr pktHdr;
    NETHdr netHdr;
    IPHdr ipHdr;
    UDPHdr udpHdr;

    const auto udpDataSize = static_cast<u_short>(data.size());
    const u_short frameLen =
      static_cast<u_short>(sizeof(NETHdr) + sizeof(IPHdr) + sizeof(UDPHdr) + udpDataSize);

    pktHdr.tv_sec = meta.t_sec;
    pktHdr.tv_usec = meta.t_usec;
    pktHdr.caplen = frameLen;
    pktHdr.len = frameLen;

    ipHdr.SetLength(static_cast<u_short>(sizeof(IPHdr) + sizeof(UDPHdr) + udpDataSize));
    // 192.168.111.51 -> 192.168.111.204
    ipHdr.source_ip[0] = 192;
    ipHdr.source_ip[1] = 168;
    ipHdr.source_ip[2] = 111;
    ipHdr.source_ip[3] = 51;
    ipHdr.dest_ip[0] = 192;
    ipHdr.dest_ip[1] = 168;
    ipHdr.dest_ip[2] = 111;
    ipHdr.dest_ip[3] = 204;

    udpHdr.SetSourcePort(5050);
    udpHdr.SetDestPort(5600);
    udpHdr.SetLength(static_cast<u_short>(sizeof(UDPHdr) + udpDataSize));

    out.write(reinterpret_cast<char *>(&pktHdr), sizeof(pktHdr));
    out.write(reinterpret_cast<char *>(&netHdr), sizeof(netHdr));
    out.write(reinterpret_cast<char *>(&ipHdr), sizeof(ipHdr));
    out.write(reinterpret_cast<char *>(&udpHdr), sizeof(udpHdr));
    out.write(data.data(), data.size());
  }
};

} // namespace tanway
