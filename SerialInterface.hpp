#ifndef SERIALINTERFACE_HPP
#define SERIALINTERFACE_HPP
#include<array>
#include "pico/stdlib.h"

enum class SerialInterfaceStatus{PROCESSING, OVERFLOW, LINE_READY, BAD_PARSE, VALID_MESSAGE};

class SerialInterface {
    public:
        void initialize();
        void execute();
        SerialInterfaceStatus get_status(){return status_;};
        std::array<float, 4> get_commands(){return speed_cmds_;};
    
    private:
        void parse_buffer();
        void poll_stream();
        const float extract_float(const uint start_idx, const uint end_idx) const;
        SerialInterfaceStatus status_;
        static constexpr uint MAX_SERIAL_BUFFER = 64;
        char buffer_[MAX_SERIAL_BUFFER];
        uint n_buffer_;
        std::array<float, 4> speed_cmds_{0,0,0,0};
};

#endif
