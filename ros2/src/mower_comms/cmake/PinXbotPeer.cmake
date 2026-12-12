# The pinned host dispatcher exposes the UDP origin but does not check it.
# Add the mower's receive and send guard at the dispatcher boundary, keeping
# the pinned library, discovery, callbacks, generated bindings and wire ABI.
set(_xbot_interface_dir "${XBOT_FRAMEWORK_DIR}/libxbot-service-interface/src")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_xbot_interface_dir}/ServiceIO.cpp")
file(READ "${_xbot_interface_dir}/ServiceIO.cpp" _xbot_io)
## Patch the private dispatcher copy only when the pinned source matches the anchor.
function(_openmower_xbot_insert anchor replacement)
  string(FIND "${_xbot_io}" "${anchor}" _index)
  if(_index EQUAL -1)
    message(FATAL_ERROR "The pinned xbot dispatcher changed. Review the endpoint guard insertion points.")
  endif()
  string(REPLACE "${anchor}" "${replacement}" _xbot_io "${_xbot_io}")
  set(_xbot_io "${_xbot_io}" PARENT_SCOPE)
endfunction()
_openmower_xbot_insert("#include <spdlog/spdlog.h>" "#include <spdlog/spdlog.h>\n#include \"wire_peer.hpp\"")
_openmower_xbot_insert([=[  return TransmitPacket(ip, port, data);]=] [=[
  if (data.size() < sizeof(datatypes::XbotHeader)) return false;
  const auto* outgoing = reinterpret_cast<const datatypes::XbotHeader*>(data.data());
  if (!mower_comms::wire::peers.send(service_id, {ip, port}, outgoing->message_type == datatypes::MessageType::CLAIM,
                                    std::chrono::steady_clock::now())) return false;
  return TransmitPacket(ip, port, data);]=])
_openmower_xbot_insert([=[        switch (header->message_type) {]=] [=[
        uint32_t expected_ip = 0;
        uint16_t expected_port = 0;
        if (header->protocol_version != 1 || !service_discovery->GetEndpoint(header->service_id, expected_ip, expected_port) ||
            sender_ip != expected_ip || sender_port != expected_port) continue;
        const bool ack = header->message_type == datatypes::MessageType::CLAIM;
        if (ack && (header->arg1 != 1 || header->payload_size != 0)) continue;
        if (!mower_comms::wire::peers.receive(header->service_id, {sender_ip, sender_port}, ack, header->sequence_no,
                                           header->timestamp, std::chrono::steady_clock::now(),
                                           &mower_comms::wire::observation_time,
                                           header->message_type == datatypes::MessageType::TRANSACTION && header->arg1 == 0)) continue;
        switch (header->message_type) {]=])
_openmower_xbot_insert([=[      for (const auto &[service_id, callbacks] : timed_out_services) {]=] [=[
      for (const auto &[service_id, callbacks] : timed_out_services) {
        mower_comms::wire::peers.revoke(service_id);]=])
_openmower_xbot_insert([=[    endpoint_map_.erase(service_id);
  }

  EnsureServiceState(service_id);]=] [=[
    endpoint_map_.erase(service_id);
    mower_comms::wire::peers.revoke(service_id);
  }

  EnsureServiceState(service_id);]=])
## Compiled dispatcher copy in the build tree. The submodule stays unchanged.
set(_guarded_service_io "${CMAKE_CURRENT_BINARY_DIR}/guarded/ServiceIO.cpp")
file(CONFIGURE OUTPUT "${_guarded_service_io}" CONTENT "${_xbot_io}" @ONLY)
get_property(_xbot_interface_sources TARGET xbot-service-interface PROPERTY SOURCES)
list(REMOVE_ITEM _xbot_interface_sources "src/ServiceIO.cpp")
set_property(TARGET xbot-service-interface PROPERTY SOURCES "${_xbot_interface_sources};${_guarded_service_io}")
target_include_directories(xbot-service-interface PRIVATE "${_xbot_interface_dir}" "${CMAKE_CURRENT_SOURCE_DIR}/src")
