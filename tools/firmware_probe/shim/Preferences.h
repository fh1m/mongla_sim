#pragma once
#include <map>
#include <string>
#include <cstdint>
// RAM-only NVS namespace. Nothing is loaded from or persisted to a physical board.
class Preferences {
    inline static std::map<std::string,double> values;
    std::string ns;
    bool ro = true;
    template<class T> T get(const char* key, T fallback) const {
        auto it=values.find(ns+key); return it==values.end()?fallback:static_cast<T>(it->second);
    }
    template<class T> size_t put(const char* key, T v) {
        if (ro || ns.empty()) return 0;
        values[ns+key]=v; return sizeof(T);
    }
public:
    bool begin(const char* n, bool read_only) { ns=std::string(n)+"/"; ro=read_only; return true; }
    void end() { ns.clear(); ro=true; }
#define PREF_ACCESS(suffix, type) type get##suffix(const char*k,type d)const{return get(k,d);} size_t put##suffix(const char*k,type v){return put(k,v);}
    PREF_ACCESS(Float,float) PREF_ACCESS(Char,int8_t) PREF_ACCESS(UInt,uint32_t) PREF_ACCESS(UChar,uint8_t)
#undef PREF_ACCESS
};
