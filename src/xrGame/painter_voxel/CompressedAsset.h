#pragma once
// Uses the engine's existing miniz implementation. No external DLL/runtime.
#ifndef MINIZ_NO_ZLIB_COMPATIBLE_NAMES
#define MINIZ_NO_ZLIB_COMPATIBLE_NAMES
#endif
#include "../../3rd party/optick-git/src/optick_miniz.h"
#include <cstdint>
#include <stdexcept>
#include <vector>
namespace gfy_asset_codec {
// IEEE CRC-32, as stored in gzip. Eight independent table lookups replace
// eight dependent lookups in the checksum of a large decoded anatomy field.
inline std::uint32_t fieldChecksum(const std::uint8_t* data,std::size_t length,std::uint32_t previous=0){
 struct Tables {
  std::uint32_t value[8][256]{};
  Tables(){
   for(unsigned i=0;i<256;++i){
    std::uint32_t crc=i;
    for(unsigned bit=0;bit<8;++bit)crc=(crc>>1)^((crc&1u)?0xedb88320u:0u);
    value[0][i]=crc;
   }
   for(unsigned n=1;n<8;++n)for(unsigned i=0;i<256;++i){
    const auto crc=value[n-1][i];value[n][i]=(crc>>8)^value[0][crc&255u];
   }
  }
 };
 static const Tables tables;
 const auto& t=tables.value;
 std::uint32_t crc=~previous;
 while(length>=8){
  const std::uint32_t first=crc^std::uint32_t(data[0])^(std::uint32_t(data[1])<<8)
      ^(std::uint32_t(data[2])<<16)^(std::uint32_t(data[3])<<24);
  crc=t[7][first&255u]^t[6][(first>>8)&255u]^t[5][(first>>16)&255u]^t[4][first>>24]
     ^t[3][data[4]]^t[2][data[5]]^t[1][data[6]]^t[0][data[7]];
  data+=8;length-=8;
 }
 for(std::size_t i=0;i<length;++i)crc=(crc>>8)^t[0][(crc^data[i])&255u];
 return ~crc;
}
struct GzipMember {std::size_t offset,length;std::uint32_t size,crc;};
inline GzipMember gzipMember(const std::vector<std::uint8_t>& bytes){
 auto require=[](bool ok,const char*why){if(!ok)throw std::runtime_error(why);};
 require(bytes.size()>=18&&bytes[0]==31&&bytes[1]==139&&bytes[2]==8,"asset_gzip_header");
 const unsigned flags=bytes[3];require(!(flags&0xe0),"asset_gzip_flags");
 const size_t end=bytes.size()-8;size_t p=10;
 auto word=[&](size_t n){return std::uint32_t(bytes[n])|(std::uint32_t(bytes[n+1])<<8)|(std::uint32_t(bytes[n+2])<<16)|(std::uint32_t(bytes[n+3])<<24);};
 if(flags&4){require(p+2<=end,"asset_gzip_extra");unsigned n=bytes[p]|(unsigned(bytes[p+1])<<8);p+=2;require(n<=end-p,"asset_gzip_extra");p+=n;}
 for(unsigned flag:{8u,16u})if(flags&flag){while(p<end&&bytes[p])++p;require(p<end,"asset_gzip_string");++p;}
 if(flags&2){require(p+2<=end,"asset_gzip_header_crc");unsigned actual=mz_crc32(MZ_CRC32_INIT,bytes.data(),p)&65535u;require(actual==(bytes[p]|unsigned(bytes[p+1])<<8),"asset_gzip_header_crc");p+=2;}
 const auto size=word(end+4);require(p<end&&size>0&&size<=256u*1024u*1024u,"asset_gzip_size");
 return {p,end-p,size,word(end)};
}
// Stream through the DEFLATE history and copy directly into the two final tissue arrays.
// Before the dictionary fills, non-wrapping mode rejects references before the first byte.
template<typename Sink>
inline void decodeBlocks(const std::vector<std::uint8_t>& bytes,Sink&& sink){
 const auto member=gzipMember(bytes);
 const auto* input=bytes.data()+member.offset;
 std::size_t used=0,written=0;
 std::uint32_t crc=0;
 tinfl_decompressor decoder;tinfl_init(&decoder);
 std::vector<std::uint8_t> dictionary(64*1024);
 for(;;){
  std::size_t consumed=member.length-used,produced=dictionary.size();
  const auto status=tinfl_decompress(&decoder,input+used,&consumed,dictionary.data(),dictionary.data(),&produced,
    written?0:TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF);
  used+=consumed;
  if(produced>member.size-written)throw std::runtime_error("asset_gzip_deflate");
  if(produced){
   sink(dictionary.data(),produced,member.size);
   crc=fieldChecksum(dictionary.data(),produced,crc);
   written+=produced;
  }
  if(status==TINFL_STATUS_DONE)break;
  if(status!=TINFL_STATUS_HAS_MORE_OUTPUT || produced!=dictionary.size())throw std::runtime_error("asset_gzip_deflate");
 }
 if(used!=member.length||written!=member.size)throw std::runtime_error("asset_gzip_deflate");
 if(crc!=member.crc)throw std::runtime_error("asset_gzip_crc");
}

inline std::vector<std::uint8_t> gunzip(const std::vector<std::uint8_t>& bytes){
 const auto member=gzipMember(bytes);
 std::vector<std::uint8_t> out(member.size);tinfl_decompressor decoder;tinfl_init(&decoder);
 size_t input=member.length,output=out.size();
 const auto status=tinfl_decompress(&decoder,bytes.data()+member.offset,&input,out.data(),out.data(),&output,TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF);
 if(status!=TINFL_STATUS_DONE||input!=member.length||output!=out.size())throw std::runtime_error("asset_gzip_deflate");
 if(fieldChecksum(out.data(),out.size())!=member.crc)throw std::runtime_error("asset_gzip_crc");
 return out;
}
}
