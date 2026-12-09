module github.com/ClemensElflein/open_mower_ros/utils/soundctl

go 1.27.0

require (
	github.com/fxamacker/cbor/v2 v2.9.3
	github.com/google/go-cmp v0.7.0
	github.com/hajimehoshi/go-mp3 v0.3.4
	github.com/spf13/cobra v1.10.2
	github.com/xtech/definitions-open-mower/golang v0.8.0
	github.com/xtech/xbot_framework/xbot_service_interface_go v1.2.0
	go.yaml.in/yaml/v3 v3.0.6
	golang.org/x/term v0.47.0
)

require (
	github.com/inconshreveable/mousetrap v1.1.0 // indirect
	github.com/spf13/pflag v1.0.9 // indirect
	github.com/x448/float16 v0.8.4 // indirect
	golang.org/x/sys v0.50.0 // indirect
)

replace github.com/xtech/xbot_framework/xbot_service_interface_go => ./third_party/xbot-go
