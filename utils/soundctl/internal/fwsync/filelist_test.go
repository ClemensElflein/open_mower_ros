package fwsync

import (
	"encoding/binary"
	"strings"
	"testing"
)

// Mirror of the FileList wire layout (services/file_service.json): every entry is
// a NUL padded char[132] path plus the uint32 hash of its sidecar.
const (
	testListPathLen   = 132                 // Padded pathname width in bytes.
	testListEntryLen  = testListPathLen + 4 // Path plus the four-byte hash.
	testListHeaderLen = 8                   // Directory size and page count.
)

// TestParseFileListPayload checks that page length, directory size and file hash stay
// distinct.
func TestParseFileListPayload(t *testing.T) {
	// Payload: total=2, count=1, one entry.
	payload := make([]byte, testListHeaderLen+testListEntryLen)
	binary.LittleEndian.PutUint32(payload[0:4], 2)
	binary.LittleEndian.PutUint32(payload[4:8], 1)
	copy(payload[testListHeaderLen:testListHeaderLen+testListPathLen], "/sounds/en_hi-i-am-steve.mp3")
	binary.LittleEndian.PutUint32(payload[testListHeaderLen+testListPathLen:testListHeaderLen+testListEntryLen], 0xDEADBEEF)

	total, entries, err := parseFileList(payload)
	if err != nil {
		t.Fatal(err)
	}
	if total != 2 {
		t.Fatalf("total = %d, want 2", total)
	}
	if len(entries) != 1 {
		t.Fatalf("len(entries) = %d, want 1", len(entries))
	}
	if entries[0].Path != "/sounds/en_hi-i-am-steve.mp3" {
		t.Fatalf("path = %q, want /sounds/en_hi-i-am-steve.mp3", entries[0].Path)
	}
	if entries[0].Hash != 0xDEADBEEF {
		t.Fatalf("hash = %#x, want 0xDEADBEEF", entries[0].Hash)
	}
}

// TestParseFileListPayloadEmpty accepts a header-only response for an empty directory.
func TestParseFileListPayloadEmpty(t *testing.T) {
	payload := make([]byte, testListHeaderLen)
	binary.LittleEndian.PutUint32(payload[0:4], 0)
	binary.LittleEndian.PutUint32(payload[4:8], 0)

	total, entries, err := parseFileList(payload)
	if err != nil {
		t.Fatal(err)
	}
	if total != 0 || len(entries) != 0 {
		t.Fatalf("empty dir: total=%d len=%d, want 0/0", total, len(entries))
	}
}

// TestParseFileListPayloadTruncated rejects a missing entry promised by the header.
func TestParseFileListPayloadTruncated(t *testing.T) {
	payload := make([]byte, testListHeaderLen)
	binary.LittleEndian.PutUint32(payload[0:4], 1)
	binary.LittleEndian.PutUint32(payload[4:8], 1)

	if _, _, err := parseFileList(payload); err == nil {
		t.Fatal("expected an error for a truncated payload, got nil")
	}
}

// TestParseFileListPayloadLongPath preserves a path at the maximum firmware length.
func TestParseFileListPayloadLongPath(t *testing.T) {
	// A path exactly at the schema limit of FileWrite.Path (128 characters), NUL terminated
	// inside the 132-byte field: the 4 bytes behind it stay zero (terminator + alignment).
	const maxPathChars = 128
	payload := make([]byte, testListHeaderLen+testListEntryLen)
	binary.LittleEndian.PutUint32(payload[0:4], 1)
	binary.LittleEndian.PutUint32(payload[4:8], 1)
	longPath := "/sounds/" + strings.Repeat("x", maxPathChars-len("/sounds/"))
	copy(payload[testListHeaderLen:testListHeaderLen+len(longPath)], longPath)

	_, entries, err := parseFileList(payload)
	if err != nil {
		t.Fatal(err)
	}
	if len(entries) != 1 {
		t.Fatalf("len(entries) = %d, want 1", len(entries))
	}
	if entries[0].Path != longPath {
		t.Fatalf("path = %q, want %q", entries[0].Path, longPath)
	}
}
