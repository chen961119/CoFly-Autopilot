#pragma once
#include <map>
#include <string>
#include <cstring>
#include <stdint.h>
constexpr int FILE_READ=0, O_RDWR=2, O_CREAT=4;
inline std::map<std::string,std::string> memory;
struct File {
  std::string* ptr;
  explicit operator bool() const {return ptr!=nullptr;}
  size_t size()const{return ptr->size();}
  bool close(){return true;}
  bool sync(){return true;}
  bool truncate(size_t n){ptr->resize(n);return true;}
  size_t read(uint8_t *p,size_t n){if(n>size())return 0;memcpy(p,ptr->data(),n);return n;}
  size_t write(const uint8_t *p,size_t n){ptr->assign((const char*)p,n);return n;}
};
using FsFile=File;
struct Card {
  File open(const char *name,int mode){if(!memory.count(name)&&mode==0)return {nullptr};return {&memory[name]};}
  void remove(const char *name){memory.erase(name);}
};
inline struct Mock:Card {Card sdfs;} SD;
