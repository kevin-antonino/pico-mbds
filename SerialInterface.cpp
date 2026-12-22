#include "SerialInterface.hpp"
#include <cstdlib>
#include <cstring>
#include <cmath> 

void SerialInterface::initialize(){
    stdio_init_all(); // USB only for now 
}

void SerialInterface::execute(){
    poll_stream();
    if (status_ == SerialInterfaceStatus::LINE_READY){
        parse_buffer();
    }
}

void SerialInterface::poll_stream(){
    int c;
    if (status_ != SerialInterfaceStatus::PROCESSING){
        status_ = SerialInterfaceStatus::PROCESSING;
        n_buffer_ = 0;
    }

    while ((c = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) { 
        if ((c == '\n') || (c == '\0') || (c == '\r')){
            if (n_buffer_ == 0){
               continue; // Blank line
            }
            status_ = SerialInterfaceStatus::LINE_READY;
            return;
        } else if (n_buffer_ > MAX_SERIAL_BUFFER-1){
            status_ = SerialInterfaceStatus::OVERFLOW;
            return;
        } else {
            buffer_[n_buffer_] = c;
            n_buffer_++;
        }
    }
}

const float SerialInterface::extract_float(const uint start_idx, const uint end_idx) const {
    const uint len = end_idx - start_idx;
    if ((start_idx >= end_idx) || (end_idx > n_buffer_) || (len >= MAX_SERIAL_BUFFER - 1)) {
        return NAN; 
    }

    char temp[MAX_SERIAL_BUFFER];
    std::memcpy(temp, buffer_ + start_idx, len);
    temp[len] = '\0'; 

    char* parse_end = nullptr;
    const float num = std::strtof(temp, &parse_end);

    if (parse_end == temp) {
        return NAN;
    } else {
        return num;
    }
}

void SerialInterface::parse_buffer(){
    std::array<float, 4> parsed_speed_cmds{0,0,0,0};
    std::array<uint, 3> comma_idx{0,0,0};
    uint n_commas = 0; 

    // Ensure start and end are good
    buffer_[n_buffer_] = '\0'; 
    if (buffer_[0] != 'c'){ 
        status_ = SerialInterfaceStatus::BAD_PARSE;
        return; // unknown starting character
    }

    // Find where the commas are
    for (int i{1}; i<n_buffer_; ++i){
        if (buffer_[i] == ','){
            comma_idx[n_commas] = i;
            n_commas++;
        }
    }

    if (n_commas != 3){ // Needs exactly 3
        status_ = SerialInterfaceStatus::BAD_PARSE;
        return;
    }

    // Extract commands
    parsed_speed_cmds[0] = extract_float(1, comma_idx[0]);
    parsed_speed_cmds[1] = extract_float(comma_idx[0]+1, comma_idx[1]);
    parsed_speed_cmds[2] = extract_float(comma_idx[1]+1, comma_idx[2]);
    parsed_speed_cmds[3] = extract_float(comma_idx[2]+1, n_buffer_);

    // Check for nan / infs
    for (int i{}; i<4; ++i){
        if (!std::isfinite(parsed_speed_cmds[i])){
            status_ = SerialInterfaceStatus::BAD_PARSE;
            return;         
        }
    } 
    speed_cmds_ = parsed_speed_cmds; // update only if valid
    status_ = SerialInterfaceStatus::VALID_MESSAGE;
}
