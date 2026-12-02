#pragma once
#include "route_authority.hpp"
#include <cerrno>
#include <fstream>
#include <system_error>
#include <sys/file.h>
#include <unistd.h>
#include <fcntl.h>

namespace sab {
inline RouteMap load_map(const std::string &path) {
    std::ifstream file(path);
    return RouteMap::read(file);
}

// Reserve a monotone incarnation before any poll. The exclusive descriptor
// is held for the gateway's lifetime. Torn/missing old records require
// recommissioning after the previous lease and occupancy have been fenced.
class Incarnation {
    int fd_=-1;
    uint64_t epoch_{};
    static constexpr uint64_t check=0x28fe423ab915ced1ULL;
    void require(bool ok,const char *what) {
        if(!ok) {const int code=errno; if(fd_>=0) close(fd_); fd_=-1;
                 throw std::system_error(code?code:EINVAL,std::generic_category(),what);}
    }
public:
    explicit Incarnation(const std::string &path) {
        if(path.empty()) throw std::invalid_argument("a persistent incarnation file is required");
        fd_=open(path.c_str(),O_RDWR|O_CREAT|O_EXCL|O_CLOEXEC,0600);
        const bool fresh=fd_>=0;
        if(!fresh && errno==EEXIST) fd_=open(path.c_str(),O_RDWR|O_CLOEXEC);
        require(fd_>=0,"open incarnation");
        require(flock(fd_,LOCK_EX|LOCK_NB)==0,"acquire incarnation");
        std::array<uint64_t,2> words{};
        if(!fresh) {
            require(pread(fd_,words.data(),sizeof(words),0)==sizeof(words),"read incarnation");
            require(words[0] && words[0]!=UINT64_MAX && (words[0]^check)==words[1],"validate incarnation");
        }
        epoch_=words[0]+1;
        words={epoch_,epoch_^check};
        require(pwrite(fd_,words.data(),sizeof(words),0)==sizeof(words)&&fsync(fd_)==0,"persist incarnation");
        if(fresh) {
            const auto slash=path.find_last_of('/');
            const auto dir=slash==std::string::npos?".":slash==0?"/":path.substr(0,slash);
            const int parent=open(dir.c_str(),O_RDONLY|O_CLOEXEC);
            require(parent>=0,"open incarnation directory");
            const int synced=fsync(parent);
            close(parent);
            require(synced==0,"persist incarnation directory");
        }
    }
    Incarnation(const Incarnation&)=delete;
    Incarnation &operator=(const Incarnation&)=delete;
    ~Incarnation() {if(fd_>=0) close(fd_);}
    uint64_t epoch() const {return epoch_;}
};
}
