package fwsync

import (
	"crypto/sha256"
	"fmt"
	"sort"
	"strings"
)

// StoreKey returns a registry tag for a language's rendered files. It hashes sorted pairs of
// filenames and full render keys so variant order matters when it changes the audio assigned
// to a filename. Using the full keys avoids collisions from the short CRC32 fingerprints.
func (c *Config) StoreKey() string {
	jobs := c.RenderJobs()
	entries := make([]string, 0, len(jobs))
	for _, job := range jobs {
		entries = append(entries, job.File+"\t"+job.Identity.Key())
	}
	sort.Strings(entries)

	h := sha256.New()
	for _, e := range entries {
		// NUL-terminated: unambiguous for any text without a NUL, which a spoken text has no
		// reason to contain.
		fmt.Fprintf(h, "%s\x00", e)
	}
	sum := fmt.Sprintf("%x", h.Sum(nil)[:6])

	// Without a language there is nothing to prefix and a leading "-" would not be a valid
	// registry tag; Validate() rejects that case for any file with tts texts anyway.
	if lang := strings.TrimSpace(c.Language); lang != "" {
		return lang + "-" + sum
	}
	return sum
}
