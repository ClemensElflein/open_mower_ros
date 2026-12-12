//go:build linux

package fwsync

import (
	"bytes"
	"context"
	"encoding/binary"
	"net"
	"os"
	"path/filepath"
	"sync"
	"sync/atomic"
	"syscall"
	"testing"
	"time"

	"github.com/fxamacker/cbor/v2"
	"github.com/xtech/definitions-open-mower/golang/fileservice"
	"github.com/xtech/definitions-open-mower/golang/soundservice"
	"github.com/xtech/xbot_framework/xbot_service_interface_go/xbot"
)

// TestSyncPinsAllOperationsToFirmwarePeer checks service selection across a firmware
// restart.
func TestSyncPinsAllOperationsToFirmwarePeer(t *testing.T) {
	loopback, err := net.InterfaceByName("lo")
	if err != nil {
		t.Fatal(err)
	}
	ctx, cancel := context.WithTimeout(context.Background(), 4*time.Second)
	defer cancel()
	var workers sync.WaitGroup
	start := func(run func()) {
		workers.Go(run)
	}

	open := func(ip string) *net.UDPConn {
		conn, err := net.ListenUDP("udp4", &net.UDPAddr{IP: net.ParseIP(ip)})
		if err != nil {
			t.Fatal(err)
		}
		t.Cleanup(func() { _ = conn.Close() })
		raw, err := conn.SyscallConn()
		if err != nil {
			t.Fatal(err)
		}
		var optionErr error
		err = raw.Control(func(fd uintptr) {
			optionErr = syscall.SetsockoptIPMreqn(int(fd), syscall.IPPROTO_IP, syscall.IP_MULTICAST_IF,
				&syscall.IPMreqn{Ifindex: int32(loopback.Index)})
		})
		if err != nil || optionErr != nil {
			t.Fatalf("set loopback multicast interface: %v %v", err, optionErr)
		}
		return conn
	}
	targetIP, strangerIP := "127.0.0.2", "127.0.0.3"
	target, restarted, stranger := open(targetIP), open(targetIP), open(strangerIP)
	// Close sockets before waiting for a worker blocked in ReadFromUDP.
	defer func() {
		cancel()
		_ = target.Close()
		_ = restarted.Close()
		_ = stranger.Close()
		workers.Wait()
	}()

	group := &net.UDPAddr{IP: net.ParseIP(xbot.SDMulticastAddress), Port: xbot.MulticastPort}
	advertise := func(socket *net.UDPConn, sid uint16, address, service string, version int) func() {
		body, err := cbor.Marshal(map[string]any{
			"sid":      sid,
			"endpoint": map[string]any{"ip": address, "port": socket.LocalAddr().(*net.UDPAddr).Port},
			"desc":     map[string]any{"type": service, "version": version},
		})
		if err != nil {
			t.Fatal(err)
		}
		header := xbot.Header{ProtocolVersion: xbot.ProtocolVersion, ServiceID: sid,
			MessageType: xbot.MsgServiceAdvertisement, PayloadSize: uint32(len(body))}
		packet := append(header.Marshal(), body...)
		return func() { _, _ = socket.WriteToUDP(packet, group) }
	}

	// Both fixtures are anonymous at the robot level: neither advertises Meta.
	// Also inject a metadata-free stranger advertisement and a false endpoint
	// IP from that same wrong UDP source. They must be filtered before claiming.
	strangerSound := advertise(stranger, soundservice.ServiceID, strangerIP, "SoundService", 2)
	strangerFile := advertise(stranger, fileservice.ServiceID, strangerIP, "", 0)
	falseSource := advertise(stranger, fileservice.ServiceID, targetIP, "FileService", 2)
	falseEndpoint := advertise(target, fileservice.ServiceID, strangerIP, "FileService", 2)
	targetSound := advertise(target, soundservice.ServiceID, targetIP, "SoundService", 2)
	targetFile := advertise(target, fileservice.ServiceID, targetIP, "FileService", 2)
	restartedSound := advertise(restarted, soundservice.ServiceID, targetIP, "SoundService", 2)

	var strangers, writes, removes, definitions, volumes, oldVolumes atomic.Uint32
	var fileClaim atomic.Bool
	const oldPath = "/sounds/fixture-orphan.mp3"
	start(func() {
		ticker := time.NewTicker(15 * time.Millisecond)
		defer ticker.Stop()
		allowTargetAt := time.Now().Add(100 * time.Millisecond)
		for {
			select {
			case <-ctx.Done():
				return
			case now := <-ticker.C:
				strangerSound()
				strangerFile()
				falseSource()
				if now.Before(allowTargetAt) {
					continue
				}
				falseEndpoint()
				targetFile()
				if definitions.Load() > 0 {
					restartedSound()
				} else if !fileClaim.Load() {
					targetSound()
				}
			}
		}
	})

	rpcBody := func(function uint8, data []byte) []byte {
		switch function {
		case 0: // FileExists
			if writes.Load() != 0 {
				return []byte{1}
			}
			return []byte{0}
		case 1: // FileRemove
			if len(data) >= xbot.DescriptorSize && bytes.HasPrefix(data[xbot.DescriptorSize:], []byte(oldPath)) {
				removes.Add(1)
			}
			return []byte{0}
		case 2: // FileWrite
			writes.Add(1)
			return binary.LittleEndian.AppendUint32(nil, 0)
		case 3: // FileList
			list := make([]byte, testListHeaderLen+testListEntryLen)
			binary.LittleEndian.PutUint32(list, 1)
			binary.LittleEndian.PutUint32(list[4:], 1)
			copy(list[testListHeaderLen:], oldPath)
			return list
		case 4: // FileStats
			return make([]byte, 16)
		default:
			return nil
		}
	}

	receive := func(socket *net.UDPConn) {
		packet := make([]byte, xbot.MaxPacketSize)
		for {
			n, sender, err := socket.ReadFromUDP(packet)
			if err != nil {
				return
			}
			h, err := xbot.UnmarshalHeader(packet[:n])
			if err != nil {
				continue
			}
			if socket == stranger {
				strangers.Add(1)
				continue
			}
			body := packet[xbot.HeaderSize:n]
			response := xbot.Header{ProtocolVersion: xbot.ProtocolVersion, ServiceID: h.ServiceID, Arg2: h.Arg2}
			var reply []byte
			switch {
			case h.MessageType == xbot.MsgClaim && h.ServiceID == fileservice.ServiceID:
				fileClaim.Store(true)
				response.MessageType, response.Arg1 = xbot.MsgClaim, 1
			case h.MessageType == xbot.MsgRPCCall && h.ServiceID == fileservice.ServiceID:
				response.MessageType = xbot.MsgRPCResponse
				reply = rpcBody(h.Arg1, body)
			case h.MessageType == xbot.MsgTransaction && h.ServiceID == soundservice.ServiceID:
				definitions.Add(1)
				continue
			case h.MessageType == xbot.MsgData && h.ServiceID == soundservice.ServiceID && bytes.Equal(body, []byte{42}):
				if socket == restarted {
					volumes.Add(1)
				} else {
					oldVolumes.Add(1)
				}
				continue
			default:
				continue
			}
			response.PayloadSize = uint32(len(reply))
			_, _ = socket.WriteToUDP(append(response.Marshal(), reply...), sender)
		}
	}
	start(func() { receive(target) })
	start(func() { receive(restarted) })
	start(func() { receive(stranger) })

	dir := t.TempDir()
	config := filepath.Join(dir, "sounds.yaml")
	text := "version: 1\nlanguage: en\nsound_path: /synthetic\nsounds:\n  SUCCESS:\n    type: mp3\n    volume: 70\n" +
		"    variants: [{file: fixture.mp3}]\n"
	if err := os.WriteFile(config, []byte(text), 0600); err != nil {
		t.Fatal(err)
	}
	frame := mpeg2Frame16k(32, "").bytes()
	if err := os.WriteFile(filepath.Join(dir, "fixture.mp3"), joinFrames(frame, frame), 0600); err != nil {
		t.Fatal(err)
	}

	opts := Options{BindIP: "127.0.0.1", PeerIP: targetIP, ConfigPath: config,
		SoundIDsPath: filepath.Join("..", "..", "..", "..", "services", "sound_service.json"),
		SoundsDir:    dir, Volume: 42, Wait: time.Second, SoundCheckTimeout: time.Second, RPCTimeout: time.Second}
	if err := Sync(ctx, opts); err != nil {
		t.Fatal(err)
	}
	deadline := time.Now().Add(200 * time.Millisecond)
	for volumes.Load() == 0 && time.Now().Before(deadline) {
		time.Sleep(time.Millisecond)
	}
	if writes.Load() != 1 || removes.Load() != 1 || definitions.Load() != 1 || volumes.Load() != 1 {
		t.Fatalf("target writes=%d cleanup=%d definitions=%d volume after restart=%d", writes.Load(), removes.Load(),
			definitions.Load(), volumes.Load())
	}
	if strangers.Load() != 0 || oldVolumes.Load() != 0 {
		t.Fatalf("unexpected operations to stranger=%d, retired SoundService volume=%d", strangers.Load(), oldVolumes.Load())
	}
}
