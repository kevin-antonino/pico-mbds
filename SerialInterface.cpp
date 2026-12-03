#include <cstdlib>
#include <cstring>
#include <cmath> 

enum class SerialInterfaceStatus{PROCESSING, OVERFLOW, LINE_READY, BAD_PARSE, VALID_MESSAGE};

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
    if ((start_idx >= end_idx) || (end_idx > n_buffer_) || (len >= MAX_SERIAL_BUFFER)) {
        return NAN; 
    }

    char temp[MAX_SERIAL_BUFFER];
    std::memcpy(temp, buffer_ + start_idx, len);
    temp[len] = '\0'; 

    char* parse_end = nullptr;
    const float num = std::strtof(temp, &parse_end);

    if (parse_end == temp) {
        return NAN;
    }

    return num;
}

void SerialInterface::parse_buffer(){
    std::array<float, 4> parsed_speed_cmds{0,0,0,0};
    std::array<uint, 3> comma_idx{0,0,0};
    uint n_commas = 0; 

    // Ensure start and end are good
    buffer[n_buffer_] = '\0'; 
    if (buffer_[0] != 'c'){ 
        status_ = SerialInterfaceStatus::BAD_PARSE;
        return; // unknown starting character
    }

    // Find where the commas are
    for (int i{}; i<n_buffer_; ++i){
        if (buffer[i] == ','){
            comma_idx[n_commas] = i;
            n_commas++;
        }
    }

    if (n_commas != 3){ // Needs exactly 3
        status_ = SerialInterfaceStatus::BAD_PARSE;
        return;
    }

    // Extract commands
    for (int i{}; i<2; ++i){
        const float cmd = extract_float(comma_idx[i]+1, comma_idx[i+1])
        if (std::isfinite(cmd)){
            parsed_speed_cmds[i] = cmd;
        } else {
            status_ = SerialInterfaceStatus::BAD_PARSE;
            return;         
        }
    }
}
