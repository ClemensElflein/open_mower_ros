package fwsync

import (
	"fmt"
	"hash/crc32"
	"math"
	"strconv"
	"strings"
)

// Round2 keeps voice settings at the two-decimal precision shared by the synthesis request,
// cache key and sidecar.
func Round2(v float64) float64 {
	return math.Round(v*100) / 100
}

// TTSIdentity describes the requested speech and encoding settings. A provider can update a
// model without changing its name, so callers may force a fresh render for the same
// identity.
type TTSIdentity struct {
	Engine          string
	Model           string // engine model id (ElevenLabs or Cartesia)
	Voice           string // engine voice id
	Language        string // ISO 639-1; sent to the engine and used as sounds/<lang>/
	Text            string
	Bitrate         string
	LoudNorm        bool
	Stability       float64
	SimilarityBoost float64
	Style           float64
	UseSpeakerBoost bool
}

// ttsKeyVersion distinguishes incompatible serializations of the render identity.
const ttsKeyVersion = "tts3"

// Key is the canonical string the fingerprint hashes. Keep it stable: it is the
// cache key that lives in the sidecar files on the robot.
func (t TTSIdentity) Key() string {
	return strings.Join([]string{
		ttsKeyVersion,
		t.Engine,
		t.Model,
		t.Voice,
		t.Language,
		strconv.FormatFloat(t.Stability, 'f', 2, 64),
		strconv.FormatFloat(t.SimilarityBoost, 'f', 2, 64),
		strconv.FormatFloat(t.Style, 'f', 2, 64),
		strconv.FormatBool(t.UseSpeakerBoost),
		strconv.FormatBool(t.LoudNorm),
		t.Bitrate,
		t.Text,
	}, "|")
}

// Fingerprint is a short, stable hash of Key (used in logs and in the sidecar).
func (t TTSIdentity) Fingerprint() string {
	return fmt.Sprintf("%08x", crc32.ChecksumIEEE([]byte(t.Key())))
}

// String renders the identity for log output, without the (long) text.
func (t TTSIdentity) String() string {
	loud := "raw"
	if t.LoudNorm {
		loud = "loudnorm"
	}
	if t.Engine == TTSEngineCartesia {
		return fmt.Sprintf("%s %s voice=%s %s %s %s", t.Engine, t.Model, t.Voice, t.Bitrate, loud, t.Language)
	}
	boost := "noboost"
	if t.UseSpeakerBoost {
		boost = "boost"
	}
	return fmt.Sprintf("%s %s voice=%s stability=%.2f style=%.2f %s %s %s %s",
		t.Engine, t.Model, t.Voice, t.Stability, t.Style, boost, t.Bitrate, loud, t.Language)
}
