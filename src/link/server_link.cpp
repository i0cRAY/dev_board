#include "link/server_link.h"

#include "link/wire.h"

namespace dev_board::link {

std::optional<BoardMessage> ServerLink::on_datagram(const Datagram& datagram) {
    return wire::decode_board_message(datagram);
}

}  // namespace dev_board::link
