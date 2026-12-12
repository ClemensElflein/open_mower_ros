package main

import (
	"os"

	"github.com/ClemensElflein/open_mower_ros/utils/soundctl/internal/cli"
)

// main runs soundctl and returns exit status 1 for a failed command.
func main() {
	if err := cli.Execute(); err != nil {
		os.Exit(1)
	}
}
