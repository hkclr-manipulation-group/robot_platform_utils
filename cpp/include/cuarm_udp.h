#ifndef CUARM_UDP_H
#define CUARM_UDP_H

#include <iostream>
#include <memory>
#include <atomic>
#include <system_error>
#include <cstring>

#include "curi_udp/c/curi_udp.h"
#include "cuarm_state.h"
#include "cuarm_message_handler.h"

struct CuarmUdpStatistics {
    uint64_t received, invalid, truncated, receive_errors, sent, send_errors;
    int last_receive_error, last_send_error;
};

template <typename UnpackT, typename PackT>
class CuarmUdp{
    public:
        CuarmUdp(const std::string& local_ip, int local_port, const std::string& remote_ip, int remote_port, 
            void (*unpack_func)(UnpackT*, char*) = nullptr,
            void (*pack_func)(PackT*, char*, int) = nullptr, 
            int buffer_size=CUARM_UDP_PACKET_CAPACITY);
        ~CuarmUdp();
        void send(PackT* data);
        void send_text(PackT* data);
        bool receive(UnpackT* data, int usec);
        // udp_select now supplies a sentinel for every complete datagram.
        bool receive(UnpackT* data, int usec, bool /*text_packet*/) {
            return receive(data, usec);
        }
        void close();
        CuarmUdpStatistics statistics() const {
            return {received_.load(), invalid_.load(), truncated_.load(), receive_errors_.load(),
                    sent_.load(), send_errors_.load(), last_receive_error_.load(), last_send_error_.load()};
        }

    private:
        void send_packed(PackT* data, bool include_terminator);
        void (*pack_function_)(PackT*, char*, int) = nullptr;
        void (*unpack_function_)(UnpackT*, char*) = nullptr;
        std::unique_ptr<udp_node> udp_node_ptr_;
        int buffer_size_;
        std::atomic<uint64_t> received_{0}, invalid_{0}, truncated_{0}, receive_errors_{0}, sent_{0}, send_errors_{0};
        std::atomic<int> last_receive_error_{0}, last_send_error_{0};
        std::string local_ip_;
        std::string remote_ip_;
};

template <typename UnpackT, typename PackT>
CuarmUdp<UnpackT, PackT>::CuarmUdp(const std::string& local_ip, int local_port, const std::string& remote_ip, int remote_port, 
    void (*unpack_func)(UnpackT*, char*),
    void (*pack_func)(PackT*, char*, int), 
    int buffer_size){
    buffer_size_ = buffer_size;
    udp_node_ptr_ = std::make_unique<udp_node>();
    local_ip_ = local_ip;
    remote_ip_ = remote_ip;
    
    //Initialize UDP node and Sockets
    int ret = udp_init(udp_node_ptr_.get(), local_ip_.c_str(), local_port, remote_ip_.c_str(), remote_port, buffer_size_);
    if (ret != 0){
        throw std::runtime_error("Failed to initialize UDP node, return code: " + std::to_string(ret));
    }

    pack_function_ = pack_func;
    unpack_function_ = unpack_func;
}

template <typename UnpackT, typename PackT>
CuarmUdp<UnpackT, PackT>::~CuarmUdp(){
    close();
}

template <typename UnpackT, typename PackT>
void CuarmUdp<UnpackT, PackT>::send(PackT* data){
    send_packed(data, false);
}

template <typename UnpackT, typename PackT>
void CuarmUdp<UnpackT, PackT>::send_text(PackT* data){
    // Existing arm controllers expect a single trailing NUL in SDK commands.
    send_packed(data, true);
}

template <typename UnpackT, typename PackT>
void CuarmUdp<UnpackT, PackT>::send_packed(PackT* data, bool include_terminator){
    if (!pack_function_) {
        throw std::runtime_error("Pack function is not defined.");
    }
    
    try {
        pack_function_(data, udp_node_ptr_->send_buffer, buffer_size_);
        const char* end = static_cast<const char*>(std::memchr(udp_node_ptr_->send_buffer, '\0', buffer_size_));
        if (!end) throw std::length_error("UDP output has no terminator");
        const int length = static_cast<int>(end - udp_node_ptr_->send_buffer) + (include_terminator ? 1 : 0);
        if (udp_send(udp_node_ptr_.get(), length) != length) {
            last_send_error_.store(udp_node_ptr_->send_error);
            throw std::system_error(udp_node_ptr_->send_error, std::system_category(), "UDP sendto");
        }
        ++sent_;
    } catch (...) {
        ++send_errors_;
        throw;
    }
}

template <typename UnpackT, typename PackT>
bool CuarmUdp<UnpackT, PackT>::receive(UnpackT* data, int usec){
    if (!unpack_function_) {
        throw std::runtime_error("Unpack function is not defined.");
    }

    const int length = udp_select(udp_node_ptr_.get(), usec, buffer_size_);
    if (udp_node_ptr_->receive_truncated) ++truncated_;
    else if (udp_node_ptr_->receive_error) ++receive_errors_;
    if (udp_node_ptr_->receive_error) last_receive_error_.store(udp_node_ptr_->receive_error);
    if (length <= 0) return false;
    bool valid = true;
    if constexpr (std::is_same_v<UnpackT, PanelCommand>) {
        if (unpack_function_ == &CuarmMessageHandler::unpack_panel_command)
            valid = CuarmMessageHandler::unpack_panel_command_checked(data, udp_node_ptr_->receive_buffer, length);
        else unpack_function_(data, udp_node_ptr_->receive_buffer);
    } else if constexpr (std::is_same_v<UnpackT, PlannerState>) {
        if (unpack_function_ == &CuarmMessageHandler::unpack_planner_state)
            valid = CuarmMessageHandler::unpack_planner_state_checked(data, udp_node_ptr_->receive_buffer, length);
        else unpack_function_(data, udp_node_ptr_->receive_buffer);
    } else {
        unpack_function_(data, udp_node_ptr_->receive_buffer);
    }
    if (valid) ++received_;
    else ++invalid_;
    return valid;
}

template <typename UnpackT, typename PackT>
void CuarmUdp<UnpackT, PackT>::close(){
    udp_close(udp_node_ptr_.get());
}

#endif //CUARM_UDP_H
