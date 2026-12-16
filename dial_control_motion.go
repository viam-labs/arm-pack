// Package dialcontrolmotion registers a viam:arm-pack:dial-control-motion
// model that implements the rdk:service:generic API. It translates Stream Deck
// dial inputs into relative arm motions.
//
// Stream Deck delivers absolute dial positions (0..DialMaxPosition) via
// DoCommand. Each call infers a direction (±1) from the change since the last
// reading, converts that into a signed step (mm or deg), and accumulates it
// into a pending bucket per axis. A background drain loop flushes the bucket
// to the arm at DrainIntervalMs, applying a per-axis acceleration multiplier
// derived from how many detents arrived inside the window.
package armpack

import (
	"context"
	"fmt"
	"math"
	"runtime/debug"
	"sync"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/arm"
	rdkgrpc "go.viam.com/rdk/grpc"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/module/trace"
	"go.viam.com/rdk/resource"
	generic "go.viam.com/rdk/services/generic"
	"go.viam.com/rdk/spatialmath"
	"gonum.org/v1/gonum/num/quat"
)

var DialControlMotion = resource.NewModel("viam", "arm-pack", "dial-control-motion")

const (
	axisModeTranslation = "translation"
	axisModeRotation    = "rotation"
)

const (
	defaultMoveMM     float64 = 1.0
	defaultMoveDeg    float64 = 1.0
	defaultDrainMs    int     = 20 // 50 Hz
	defaultMaxPos     float64 = 100
	defaultAccelThr   float64 = 1.0
	defaultAccelMax   float64 = 10.0
	defaultAccelExp   float64 = 1.5
	defaultAccelAlpha float64 = 0.4

	// defaultJogIdleOff is how long the jog wheels stay on without a dial turn
	// before they switch themselves off.
	defaultJogIdleOff = 5 * time.Minute

	// deckKeyCheckEvery is how often the deck keys are checked against the
	// state, which also retries a paint the deck refused.
	deckKeyCheckEvery = time.Second
	// deckKeyRepaintEvery repaints a deck key even when nothing changed, since
	// a restarted deck draws its keys from config.
	deckKeyRepaintEvery = 30 * time.Second
	deckKeyCallTimeout  = 2 * time.Second
)

func init() {
	resource.RegisterService(generic.API, DialControlMotion,
		resource.Registration[resource.Resource, *DialControlMotionConfig]{
			Constructor: newDialControlMotion,
		},
	)
}

type DialControlMotionConfig struct {
	ArmName string `json:"arm_name"`

	DialMoveXMM           float64 `json:"dial_move_x_mm,omitempty"`
	DialMoveYMM           float64 `json:"dial_move_y_mm,omitempty"`
	DialMoveZMM           float64 `json:"dial_move_z_mm,omitempty"`
	DialMoveOrientationMM float64 `json:"dial_move_orientation_mm,omitempty"`

	DialMoveRXDeg float64 `json:"dial_move_rx_deg,omitempty"`
	DialMoveRYDeg float64 `json:"dial_move_ry_deg,omitempty"`
	DialMoveRZDeg float64 `json:"dial_move_rz_deg,omitempty"`

	DialMaxPosition float64 `json:"dial_max_position,omitempty"`

	// DrainIntervalMs controls how often accumulated dial input is flushed to
	// the arm. Detents that arrive between flushes are summed, so faster
	// turning produces proportionally larger moves per flush.
	DrainIntervalMs int `json:"drain_interval_ms,omitempty"`

	// Acceleration: movement multiplier grows with detent rate. The raw per-window
	// count is smoothed via EWMA across drain windows so the multiplier ramps up
	// and decays gracefully instead of snapping per-flush.
	//
	//   smoothed = alpha * count + (1 - alpha) * smoothed_prev
	//   multiplier = clamp((smoothed / threshold)^exponent, 1, max)
	//
	// alpha in (0, 1]: 1 = no smoothing (instant), smaller = smoother/laggier.
	//
	// The base AccelXxx fields apply to translation axes (x/y/z/orientation).
	// AccelRotationXxx, when set, override for rotation axes (rx/ry/rz).
	// If a rotation field is unset, it falls back to the translation value.
	AccelThresholdCount float64 `json:"accel_threshold_count,omitempty"`
	AccelMaxMultiplier  float64 `json:"accel_max_multiplier,omitempty"`
	AccelExponent       float64 `json:"accel_exponent,omitempty"`
	AccelSmoothingAlpha float64 `json:"accel_smoothing_alpha,omitempty"`

	AccelRotationThresholdCount float64 `json:"accel_rotation_threshold_count,omitempty"`
	AccelRotationMaxMultiplier  float64 `json:"accel_rotation_max_multiplier,omitempty"`
	AccelRotationExponent       float64 `json:"accel_rotation_exponent,omitempty"`
	AccelRotationSmoothingAlpha float64 `json:"accel_rotation_smoothing_alpha,omitempty"`

	// JogIdleOffSec is how many seconds the jog wheels stay on without a dial
	// turn before they switch themselves off. Unset or 0 means 300; a negative
	// value keeps them on until they are switched off.
	JogIdleOffSec float64 `json:"jog_idle_off_sec,omitempty"`

	// StreamDeckName is a stream deck service whose JogKey shows whether the
	// jog wheels are on, whose AxisKey shows the axis mode, and whose
	// ManualKey shows whether the arm is in manual mode. Each key is an index
	// or name, as the deck's update_display command takes it.
	StreamDeckName string `json:"stream_deck_name,omitempty"`
	JogKey         string `json:"jog_key,omitempty"`
	AxisKey        string `json:"axis_key,omitempty"`
	ManualKey      string `json:"manual_key,omitempty"`
}

func isRotationAxis(axis string) bool {
	return axis == "rx" || axis == "ry" || axis == "rz"
}

func (cfg *DialControlMotionConfig) Validate(path string) ([]string, []string, error) {
	if cfg.ArmName == "" {
		return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "arm_name")
	}
	var optional []string
	if cfg.StreamDeckName != "" {
		if cfg.JogKey == "" && cfg.AxisKey == "" && cfg.ManualKey == "" {
			return nil, nil, fmt.Errorf("%s: stream_deck_name needs at least one of jog_key, axis_key and manual_key", path)
		}
		// Optional: the deck's keys and dials already depend on this service,
		// and the jog wheels must work while the deck is down.
		optional = append(optional, generic.Named(cfg.StreamDeckName).String())
	}
	return []string{arm.Named(cfg.ArmName).String()}, optional, nil
}

// jogIdleOff returns how long the jog wheels may sit idle before switching
// off, or 0 when they never switch off on their own.
func (cfg *DialControlMotionConfig) jogIdleOff() time.Duration {
	switch {
	case cfg.JogIdleOffSec < 0:
		return 0
	case cfg.JogIdleOffSec > 0:
		return time.Duration(cfg.JogIdleOffSec * float64(time.Second))
	}
	return defaultJogIdleOff
}

func (cfg *DialControlMotionConfig) maxPosition() float64 {
	if cfg.DialMaxPosition > 0 {
		return cfg.DialMaxPosition
	}
	return defaultMaxPos
}

func (cfg *DialControlMotionConfig) drainInterval() time.Duration {
	if cfg.DrainIntervalMs > 0 {
		return time.Duration(cfg.DrainIntervalMs) * time.Millisecond
	}
	return time.Duration(defaultDrainMs) * time.Millisecond
}

func (cfg *DialControlMotionConfig) accelThresholdCount(axis string) float64 {
	if isRotationAxis(axis) && cfg.AccelRotationThresholdCount > 0 {
		return cfg.AccelRotationThresholdCount
	}
	if cfg.AccelThresholdCount > 0 {
		return cfg.AccelThresholdCount
	}
	return defaultAccelThr
}

func (cfg *DialControlMotionConfig) accelMaxMultiplier(axis string) float64 {
	if isRotationAxis(axis) && cfg.AccelRotationMaxMultiplier > 0 {
		return cfg.AccelRotationMaxMultiplier
	}
	if cfg.AccelMaxMultiplier > 0 {
		return cfg.AccelMaxMultiplier
	}
	return defaultAccelMax
}

func (cfg *DialControlMotionConfig) accelExponent(axis string) float64 {
	if isRotationAxis(axis) && cfg.AccelRotationExponent > 0 {
		return cfg.AccelRotationExponent
	}
	if cfg.AccelExponent > 0 {
		return cfg.AccelExponent
	}
	return defaultAccelExp
}

func (cfg *DialControlMotionConfig) accelSmoothingAlpha(axis string) float64 {
	if isRotationAxis(axis) && cfg.AccelRotationSmoothingAlpha > 0 && cfg.AccelRotationSmoothingAlpha <= 1 {
		return cfg.AccelRotationSmoothingAlpha
	}
	if cfg.AccelSmoothingAlpha > 0 && cfg.AccelSmoothingAlpha <= 1 {
		return cfg.AccelSmoothingAlpha
	}
	return defaultAccelAlpha
}

func (cfg *DialControlMotionConfig) moveMM(axis string) float64 {
	switch axis {
	case "x":
		if cfg.DialMoveXMM > 0 {
			return cfg.DialMoveXMM
		}
	case "y":
		if cfg.DialMoveYMM > 0 {
			return cfg.DialMoveYMM
		}
	case "z":
		if cfg.DialMoveZMM > 0 {
			return cfg.DialMoveZMM
		}
	case "orientation":
		if cfg.DialMoveOrientationMM > 0 {
			return cfg.DialMoveOrientationMM
		}
	}
	return defaultMoveMM
}

func (cfg *DialControlMotionConfig) moveDeg(axis string) float64 {
	switch axis {
	case "rx":
		if cfg.DialMoveRXDeg > 0 {
			return cfg.DialMoveRXDeg
		}
	case "ry":
		if cfg.DialMoveRYDeg > 0 {
			return cfg.DialMoveRYDeg
		}
	case "rz":
		if cfg.DialMoveRZDeg > 0 {
			return cfg.DialMoveRZDeg
		}
	}
	return defaultMoveDeg
}

type dialControlMotion struct {
	resource.AlwaysRebuild

	name       resource.Name
	logger     logging.Logger
	cfg        *DialControlMotionConfig
	arm        arm.Arm
	cancelCtx  context.Context
	cancelFunc func()

	// Direction-inference state for each axis. Stream Deck sends absolute
	// positions, so we reconstruct ±1 from successive readings.
	dialMu        sync.Mutex
	lastDial      map[string]*float64
	lastDirection map[string]float64

	pendingMu     sync.Mutex
	pendingMoves  map[string]float64 // axis -> accumulated signed delta (mm or deg)
	pendingCounts map[string]int     // axis -> detent count this window

	// smoothedCounts is owned exclusively by drainLoop; it carries an EWMA of
	// per-axis detent count across drain windows so the acceleration multiplier
	// ramps up and decays instead of snapping per-flush.
	smoothedCounts map[string]float64

	// axisMode is "translation" or "rotation". When "rotation", dial_move_x/y/z
	// are routed to rx/ry/rz internally. dial_move_orientation is unaffected.
	// Guarded by dialMu.
	axisMode string

	// jogEnabled says whether dial turns move the arm. It starts false, so the
	// jog wheels are off after every restart or reconfigure until switched on.
	// lastJogActivity is when they were switched on or last turned while on.
	// Both are guarded by dialMu.
	jogEnabled      bool
	lastJogActivity time.Time

	now func() time.Time

	// deck is the stream deck that shows the state on deckKeys, or nil.
	// deckKeysChanged wakes deckKeyLoop when the state changes. deckKeys are
	// owned by deckKeyLoop.
	deck            resource.Resource
	deckKeysChanged chan struct{}
	deckKeys        []*deckKey
}

// deckKey is one stream deck key that shows part of the service's state.
type deckKey struct {
	key   string // index or name, as update_display takes it
	what  string // what the key shows, for logs
	paint func(ctx context.Context) (text, color string)

	shown     string // "text/color" last shown; "" before the first paint
	shownAt   time.Time
	lastError string
}

func newDialControlMotion(_ context.Context, deps resource.Dependencies, rawConf resource.Config, logger logging.Logger) (resource.Resource, error) {
	conf, err := resource.NativeConfig[*DialControlMotionConfig](rawConf)
	if err != nil {
		return nil, err
	}

	armComp, err := arm.FromProvider(deps, conf.ArmName)
	if err != nil {
		return nil, fmt.Errorf("arm %q not found in dependencies: %w", conf.ArmName, err)
	}

	cancelCtx, cancelFunc := context.WithCancel(context.Background())
	s := &dialControlMotion{
		name:            rawConf.ResourceName(),
		logger:          logger,
		cfg:             conf,
		arm:             armComp,
		cancelCtx:       cancelCtx,
		cancelFunc:      cancelFunc,
		lastDial:        make(map[string]*float64),
		lastDirection:   make(map[string]float64),
		pendingMoves:    make(map[string]float64),
		pendingCounts:   make(map[string]int),
		smoothedCounts:  make(map[string]float64),
		axisMode:        axisModeTranslation,
		now:             time.Now,
		deckKeysChanged: make(chan struct{}, 1),
	}
	if conf.StreamDeckName != "" {
		deck, err := generic.FromProvider(deps, conf.StreamDeckName)
		if err != nil {
			logger.Warnw("stream deck not available; its keys will not show the jog state or axis mode",
				"stream_deck_name", conf.StreamDeckName, "error", err)
		} else {
			s.deck = deck
			if conf.JogKey != "" {
				s.deckKeys = append(s.deckKeys, &deckKey{key: conf.JogKey, what: "jog state", paint: s.jogKeyPaint})
			}
			if conf.AxisKey != "" {
				s.deckKeys = append(s.deckKeys, &deckKey{key: conf.AxisKey, what: "axis mode", paint: s.axisKeyPaint})
			}
			if conf.ManualKey != "" {
				s.deckKeys = append(s.deckKeys, &deckKey{key: conf.ManualKey, what: "manual mode", paint: s.manualKeyPaint})
			}
		}
	}

	logger.Infow("dial-control-motion starting",
		"vcs_revision", buildRevision(),
		"drain_interval_ms", conf.DrainIntervalMs,
		"accel_threshold_count", conf.AccelThresholdCount,
		"accel_max_multiplier", conf.AccelMaxMultiplier,
		"accel_exponent", conf.AccelExponent,
		"resolved_drain_interval", s.cfg.drainInterval(),
		"resolved_translation_threshold", s.cfg.accelThresholdCount("x"),
		"resolved_translation_max", s.cfg.accelMaxMultiplier("x"),
		"resolved_translation_exponent", s.cfg.accelExponent("x"),
		"resolved_translation_alpha", s.cfg.accelSmoothingAlpha("x"),
		"resolved_rotation_threshold", s.cfg.accelThresholdCount("rx"),
		"resolved_rotation_max", s.cfg.accelMaxMultiplier("rx"),
		"resolved_rotation_exponent", s.cfg.accelExponent("rx"),
		"resolved_rotation_alpha", s.cfg.accelSmoothingAlpha("rx"),
		"jog_idle_off", s.cfg.jogIdleOff(),
	)

	go s.drainLoop()
	if s.deck != nil {
		go s.deckKeyLoop()
	}
	return s, nil
}

// buildRevision pulls the git commit (and dirty flag) baked in by `go build`
// from the binary's BuildInfo. Returns "unknown" outside a VCS tree.
func buildRevision() string {
	info, ok := debug.ReadBuildInfo()
	if !ok {
		return "unknown"
	}
	rev, modified := "unknown", ""
	for _, s := range info.Settings {
		switch s.Key {
		case "vcs.revision":
			rev = s.Value
		case "vcs.modified":
			if s.Value == "true" {
				modified = "-dirty"
			}
		}
	}
	return rev + modified
}

func (s *dialControlMotion) Name() resource.Name {
	return s.name
}

func (s *dialControlMotion) Close(_ context.Context) error {
	s.cancelFunc()
	return nil
}

func (s *dialControlMotion) Status(ctx context.Context) (map[string]any, error) {
	_, span := trace.StartSpan(ctx, "dial-control-motion::Status")
	defer span.End()
	s.dialMu.Lock()
	defer s.dialMu.Unlock()
	return map[string]any{"jog_enabled": s.jogEnabled, "axis_mode": s.axisMode}, nil
}

var supportedAxes = map[string]string{
	"dial_move_x":           "x",
	"dial_move_y":           "y",
	"dial_move_z":           "z",
	"dial_move_orientation": "orientation",
	"dial_move_rx":          "rx",
	"dial_move_ry":          "ry",
	"dial_move_rz":          "rz",
}

func (s *dialControlMotion) DoCommand(ctx context.Context, cmd map[string]any) (map[string]any, error) {
	_, span := trace.StartSpan(ctx, "dial-control-motion::DoCommand")
	defer span.End()

	if _, ok := cmd["toggle_axis_mode"]; ok {
		return s.toggleAxisMode()
	}
	if v, ok := cmd["set_axis_mode"]; ok {
		return s.setAxisMode(v)
	}
	if _, ok := cmd["toggle_jog"]; ok {
		s.dialMu.Lock()
		on := !s.jogEnabled
		s.dialMu.Unlock()
		return s.switchJog(ctx, on, "toggled")
	}
	if v, ok := cmd["set_jog_enabled"]; ok {
		on, isBool := v.(bool)
		if !isBool {
			return nil, fmt.Errorf("set_jog_enabled: value must be true or false, got %T", v)
		}
		return s.switchJog(ctx, on, "set")
	}
	if _, ok := cmd["get_jog_enabled"]; ok {
		s.dialMu.Lock()
		on := s.jogEnabled
		s.dialMu.Unlock()
		return map[string]any{"jog_enabled": on}, nil
	}
	if _, ok := cmd["toggle_manual_mode"]; ok {
		on, err := s.arm.ManualMode(ctx, nil)
		if err != nil {
			return nil, fmt.Errorf("toggle_manual_mode: read manual mode: %w", err)
		}
		return s.setManualMode(ctx, !on)
	}
	if v, ok := cmd["set_manual_mode"]; ok {
		on, isBool := v.(bool)
		if !isBool {
			return nil, fmt.Errorf("set_manual_mode: value must be true or false, got %T", v)
		}
		return s.setManualMode(ctx, on)
	}
	if _, ok := cmd["get_manual_mode"]; ok {
		on, err := s.arm.ManualMode(ctx, nil)
		if err != nil {
			return nil, fmt.Errorf("get_manual_mode: %w", err)
		}
		return map[string]any{"manual_mode": on}, nil
	}
	if _, ok := cmd["get_axis_mode"]; ok {
		s.dialMu.Lock()
		mode := s.axisMode
		s.dialMu.Unlock()
		return map[string]any{"axis_mode": mode}, nil
	}

	for key, axis := range supportedAxes {
		if v, ok := cmd[key]; ok {
			return s.handleDialMove(axis, v)
		}
	}

	err := fmt.Errorf("unknown command, supported commands: dial_move_x/y/z/orientation/rx/ry/rz, toggle_jog, set_jog_enabled, get_jog_enabled, toggle_manual_mode, set_manual_mode, get_manual_mode, toggle_axis_mode, set_axis_mode, get_axis_mode")
	s.logger.Warnw("DoCommand", "error", err)
	return nil, err
}

// setJogEnabled switches the jog wheels on or off. Switching off drops any
// turns not yet sent to the arm; a move already sent finishes.
func (s *dialControlMotion) setJogEnabled(on bool, how string) map[string]any {
	s.dialMu.Lock()
	changed := s.jogEnabled != on
	s.jogEnabled = on
	if on {
		s.lastJogActivity = s.now()
	}
	s.dialMu.Unlock()
	if !on {
		s.dropPending()
	}
	if changed {
		s.logger.Infow("jog wheels "+jogWord(on), "how", how)
		s.deckStateChanged()
	}
	return map[string]any{"jog_enabled": on}
}

// switchJog switches the jog wheels on or off for a command. Switching them on
// takes the arm out of manual mode first, since the arm takes no position
// moves in manual mode; an arm without manual mode is taken as never in it.
// If the arm cannot be asked or refuses, the jog wheels stay off.
func (s *dialControlMotion) switchJog(ctx context.Context, on bool, how string) (map[string]any, error) {
	if on {
		manual, err := s.arm.ManualMode(ctx, nil)
		if err != nil && !rdkgrpc.IsUnimplementedError(err) {
			return nil, fmt.Errorf("switch jog on: read manual mode: %w", err)
		}
		if manual {
			if _, err := s.setManualMode(ctx, false); err != nil {
				return nil, fmt.Errorf("switch jog on: %w", err)
			}
		}
	}
	return s.setJogEnabled(on, how), nil
}

// switchOffIfIdle switches the jog wheels off once they have gone
// jog_idle_off_sec without a turn.
func (s *dialControlMotion) switchOffIfIdle() {
	idle := s.cfg.jogIdleOff()
	if idle == 0 {
		return
	}
	s.dialMu.Lock()
	expired := s.jogEnabled && s.now().Sub(s.lastJogActivity) >= idle
	if expired {
		s.jogEnabled = false
	}
	s.dialMu.Unlock()
	if expired {
		s.dropPending()
		s.logger.Infow("jog wheels off", "how", "idle", "idle_for", idle)
		s.deckStateChanged()
	}
}

// deckStateChanged wakes deckKeyLoop without waiting for it.
func (s *dialControlMotion) deckStateChanged() {
	select {
	case s.deckKeysChanged <- struct{}{}:
	default:
	}
}

// deckKeyLoop keeps the deck keys showing the jog state and axis mode.
func (s *dialControlMotion) deckKeyLoop() {
	ticker := time.NewTicker(deckKeyCheckEvery)
	defer ticker.Stop()
	s.paintDeckKeys()
	for {
		select {
		case <-s.cancelCtx.Done():
			return
		case <-s.deckKeysChanged:
		case <-ticker.C:
		}
		s.paintDeckKeys()
	}
}

// paintDeckKeys sends each deck key its text and color when they differ from
// what the key last showed, or when deckKeyRepaintEvery has passed. Each key
// is sent on its own, so a key the deck refuses does not hold back the other.
// A deck error is logged once per distinct message per key, and the next
// check tries again.
func (s *dialControlMotion) paintDeckKeys() {
	for _, k := range s.deckKeys {
		s.paintDeckKey(k)
	}
}

func (s *dialControlMotion) paintDeckKey(k *deckKey) {
	ctx, cancel := context.WithTimeout(s.cancelCtx, deckKeyCallTimeout)
	defer cancel()
	text, color := k.paint(ctx)
	shown := text + "/" + color
	now := s.now()
	if k.shown == shown && now.Sub(k.shownAt) < deckKeyRepaintEvery {
		return
	}
	_, err := s.deck.DoCommand(ctx, map[string]any{"update_display": map[string]any{
		"keys": map[string]any{k.key: map[string]any{"text": text, "color": color}},
	}})
	if err != nil {
		if msg := err.Error(); msg != k.lastError {
			s.logger.Warnw("cannot show the "+k.what+" on the stream deck", "stream_deck_name", s.cfg.StreamDeckName, "key", k.key, "error", err)
			k.lastError = msg
		}
		return
	}
	k.shown = shown
	k.shownAt = now
	k.lastError = ""
}

// jogKeyPaint is what the jog key shows.
func (s *dialControlMotion) jogKeyPaint(context.Context) (text, color string) {
	s.dialMu.Lock()
	on := s.jogEnabled
	s.dialMu.Unlock()
	if on {
		return "Jog on", "green"
	}
	return "Jog off", "gray"
}

// axisKeyPaint is what the axis key shows.
func (s *dialControlMotion) axisKeyPaint(context.Context) (text, color string) {
	s.dialMu.Lock()
	mode := s.axisMode
	s.dialMu.Unlock()
	if mode == axisModeRotation {
		return "Rotate", "teal"
	}
	return "Move XYZ", "sandybrown"
}

// manualKeyPaint is what the manual key shows. The arm owns manual mode, and
// it can change without this service (from the app, or the arm's own
// timeout), so the key asks the arm on every check.
func (s *dialControlMotion) manualKeyPaint(ctx context.Context) (text, color string) {
	on, err := s.arm.ManualMode(ctx, nil)
	switch {
	case err != nil:
		return "Manual mode ?", "dimgray"
	case on:
		return "Manual mode on", "darkgoldenrod"
	}
	return "Manual mode off", "gray"
}

// setManualMode puts the arm into manual mode or takes it out. Entering it
// switches the jog wheels off first, since the arm takes no position moves
// while in manual mode.
func (s *dialControlMotion) setManualMode(ctx context.Context, on bool) (map[string]any, error) {
	if on {
		s.setJogEnabled(false, "manual mode")
	}
	if err := s.arm.SetManualMode(ctx, on, 0, nil); err != nil {
		return nil, fmt.Errorf("set manual mode %v: %w", on, err)
	}
	s.logger.Infow("arm manual mode " + jogWord(on))
	s.deckStateChanged()
	return map[string]any{"manual_mode": on}, nil
}

// dropPending discards the turns waiting for the next flush.
func (s *dialControlMotion) dropPending() {
	s.pendingMu.Lock()
	s.pendingMoves = make(map[string]float64)
	s.pendingCounts = make(map[string]int)
	s.pendingMu.Unlock()
}

func jogWord(on bool) string {
	if on {
		return "on"
	}
	return "off"
}

func (s *dialControlMotion) toggleAxisMode() (map[string]any, error) {
	s.dialMu.Lock()
	if s.axisMode == axisModeRotation {
		s.axisMode = axisModeTranslation
	} else {
		s.axisMode = axisModeRotation
	}
	mode := s.axisMode
	s.dialMu.Unlock()
	s.logger.Infow("axis mode toggled", "axis_mode", mode)
	s.deckStateChanged()
	return map[string]any{"status": "toggled", "axis_mode": mode}, nil
}

func (s *dialControlMotion) setAxisMode(v any) (map[string]any, error) {
	requested, ok := v.(string)
	if !ok {
		return nil, fmt.Errorf("set_axis_mode: value must be %q or %q, got %T", axisModeTranslation, axisModeRotation, v)
	}
	if requested != axisModeTranslation && requested != axisModeRotation {
		return nil, fmt.Errorf("set_axis_mode: value must be %q or %q, got %q", axisModeTranslation, axisModeRotation, requested)
	}
	s.dialMu.Lock()
	s.axisMode = requested
	s.dialMu.Unlock()
	s.logger.Infow("axis mode set", "axis_mode", requested)
	s.deckStateChanged()
	return map[string]any{"status": "set", "axis_mode": requested}, nil
}

// handleDialMove converts an absolute dial reading into a signed step and
// enqueues it. It does NOT call the arm; drainLoop flushes accumulated moves.
func (s *dialControlMotion) handleDialMove(axis string, dialValue any) (map[string]any, error) {
	dialVal, ok := toFloat64(dialValue)
	if !ok {
		return nil, fmt.Errorf("%s: invalid dial value %v", axis, dialValue)
	}

	s.dialMu.Lock()
	// In rotation mode, route x/y/z to rx/ry/rz so all downstream state
	// (direction inference, pending bucket, EWMA) is keyed by the effective
	// axis. orientation and rx/ry/rz are pass-through.
	if s.axisMode == axisModeRotation {
		switch axis {
		case "x":
			axis = "rx"
		case "y":
			axis = "ry"
		case "z":
			axis = "rz"
		}
	}
	if !s.jogEnabled {
		// Keep following the dial so the first turn after switching on is
		// measured from where it actually is.
		v := dialVal
		s.lastDial[axis] = &v
		delete(s.lastDirection, axis)
		s.dialMu.Unlock()
		return map[string]any{"status": "jog_disabled", "axis": axis, "position": dialVal}, nil
	}
	last, seen := s.lastDial[axis]
	if !seen || last == nil {
		v := dialVal
		s.lastDial[axis] = &v
		s.dialMu.Unlock()
		return map[string]any{"status": "dial_initialized", "axis": axis, "position": dialVal}, nil
	}

	maxPos := s.cfg.maxPosition()
	delta := dialVal - *last
	// Rollover correction: if the jump is more than half the range, it wrapped.
	if delta > maxPos/2 {
		delta -= maxPos + 1
	} else if delta < -maxPos/2 {
		delta += maxPos + 1
	}

	lastDir := s.lastDirection[axis]
	if delta == 0 {
		// Stream Deck is retransmitting the same value. Two cases:
		//   1. Dial is at a saturation boundary (0 or maxPos) AND lastDir's
		//      sign matches the boundary direction — user is still pushing
		//      past the limit. Synthesize a 1-unit detent in lastDir so motion
		//      continues. When the user releases, Stream Deck stops calling.
		//   2. Dial is sitting still anywhere else — genuine no-op.
		atZero := dialVal == 0 && lastDir < 0
		atMax := dialVal == s.cfg.maxPosition() && lastDir > 0
		if !atZero && !atMax {
			*last = dialVal
			s.dialMu.Unlock()
			return map[string]any{"status": "no_change", "axis": axis, "position": dialVal}, nil
		}
		delta = lastDir
	}

	var direction float64
	if *last == 0 && lastDir != 0 {
		// At the zero boundary, the dial can't go lower so the value bounces
		// back up — continue in the last known direction instead of reversing.
		direction = lastDir
	} else if delta < 0 {
		direction = -1
	} else {
		direction = 1
	}
	s.lastDirection[axis] = direction
	*last = dialVal
	s.lastJogActivity = s.now()
	s.dialMu.Unlock()

	var step float64
	switch axis {
	case "rx", "ry", "rz":
		step = s.cfg.moveDeg(axis) * direction
	default:
		step = s.cfg.moveMM(axis) * direction
	}

	// Stream Deck sends coarse position samples — a single DoCommand can
	// represent multiple detents of dial movement. Use the absolute delta
	// (clamped to ≥1) as the count contribution so the acceleration EWMA sees
	// how fast the user is actually spinning, regardless of drain interval.
	// step itself is left at one detent per call; only the multiplier scales.
	deltaCount := int(math.Abs(delta))
	if deltaCount < 1 {
		deltaCount = 1
	}

	s.pendingMu.Lock()
	s.pendingMoves[axis] += step
	s.pendingCounts[axis] += deltaCount
	pendingForAxis := s.pendingMoves[axis]
	countForAxis := s.pendingCounts[axis]
	s.pendingMu.Unlock()

	s.logger.Debugw("dial detent queued",
		"axis", axis,
		"dial_value", dialVal,
		"delta", delta,
		"delta_count", deltaCount,
		"direction", direction,
		"step", step,
		"pending", pendingForAxis,
		"count", countForAxis,
	)

	return map[string]any{"status": "queued", "axis": axis, "step": step}, nil
}

// drainLoop ticks at drain_interval_ms. Every tick it advances the per-axis
// smoothed-count EWMA (so multiplier decays even on quiet windows), and if any
// motion was accumulated this window, flushes it to the arm.
func (s *dialControlMotion) drainLoop() {
	ticker := time.NewTicker(s.cfg.drainInterval())
	defer ticker.Stop()

	for {
		select {
		case <-s.cancelCtx.Done():
			return
		case <-ticker.C:
			s.switchOffIfIdle()

			s.pendingMu.Lock()
			pending := s.pendingMoves
			counts := s.pendingCounts
			s.pendingMoves = make(map[string]float64)
			s.pendingCounts = make(map[string]int)
			s.pendingMu.Unlock()

			s.dialMu.Lock()
			on := s.jogEnabled
			s.dialMu.Unlock()
			if !on {
				// Turns queued just before switching off never reach the arm,
				// and acceleration starts from zero when switched back on.
				clear(s.smoothedCounts)
				continue
			}

			s.advanceSmoothedCounts(counts)

			if len(pending) == 0 {
				continue
			}

			multipliers := make(map[string]float64, len(pending))
			for axis := range pending {
				multipliers[axis] = s.accelMultiplier(s.smoothedCounts[axis], axis)
			}
			s.logger.Debugw("dial drain flush",
				"pending", pending,
				"counts", counts,
				"smoothed", s.smoothedCounts,
				"multipliers", multipliers,
			)
			if err := s.flushMoves(pending, multipliers); err != nil {
				s.logger.Warnw("arm move failed", "error", err)
			}
		}
	}
}

// advanceSmoothedCounts updates the per-axis EWMA based on this window's raw
// counts. Active axes (count > 0) ease toward count; previously-active axes
// with no detents this window decay toward zero. Tiny residuals are pruned.
// Alpha is per-axis so translation and rotation can be tuned separately.
func (s *dialControlMotion) advanceSmoothedCounts(counts map[string]int) {
	for axis, c := range counts {
		alpha := s.cfg.accelSmoothingAlpha(axis)
		s.smoothedCounts[axis] = alpha*float64(c) + (1-alpha)*s.smoothedCounts[axis]
	}
	for axis, sm := range s.smoothedCounts {
		if _, active := counts[axis]; active {
			continue
		}
		alpha := s.cfg.accelSmoothingAlpha(axis)
		decayed := (1 - alpha) * sm
		if decayed < 0.05 {
			delete(s.smoothedCounts, axis)
		} else {
			s.smoothedCounts[axis] = decayed
		}
	}
}

// accelMultiplier returns the movement multiplier for a given smoothed count
// on a specific axis. At smoothed = threshold the multiplier is exactly 1×;
// below threshold it is pinned to 1× (we never slow motion below base).
// Translation vs rotation use independently-configurable curves.
func (s *dialControlMotion) accelMultiplier(smoothed float64, axis string) float64 {
	threshold := s.cfg.accelThresholdCount(axis)
	if smoothed <= threshold {
		return 1.0
	}
	multiplier := math.Pow(smoothed/threshold, s.cfg.accelExponent(axis))
	return math.Min(multiplier, s.cfg.accelMaxMultiplier(axis))
}

// flushMoves applies all accumulated deltas in a single EndPosition /
// MoveToPosition round-trip. Translation axes update the position vector;
// rotation axes are composed onto the orientation quaternion. Multipliers
// (one per axis) are pre-computed by drainLoop from the smoothed EWMA.
func (s *dialControlMotion) flushMoves(pending, multipliers map[string]float64) error {
	currentPose, err := s.arm.EndPosition(s.cancelCtx, map[string]any{})
	if err != nil {
		return fmt.Errorf("failed to get arm position: %w", err)
	}

	pt := currentPose.Point()
	ori := currentPose.Orientation()

	mul := func(axis string) float64 {
		if m, ok := multipliers[axis]; ok {
			return m
		}
		return 1.0
	}

	for axis, delta := range pending {
		if axis == "rx" || axis == "ry" || axis == "rz" {
			continue
		}
		delta *= mul(axis)
		switch axis {
		case "x":
			pt.X += delta
		case "y":
			pt.Y += delta
		case "z":
			pt.Z += delta
		case "orientation":
			ov := ori.OrientationVectorRadians()
			pt = r3.Vector{
				X: pt.X + ov.OX*delta,
				Y: pt.Y + ov.OY*delta,
				Z: pt.Z + ov.OZ*delta,
			}
		}
	}

	for _, axis := range []string{"rx", "ry", "rz"} {
		delta, ok := pending[axis]
		if !ok {
			continue
		}
		delta *= mul(axis)
		newPose, err := rotatePose(spatialmath.NewPose(pt, ori), axis, delta)
		if err != nil {
			return err
		}
		pt = newPose.Point()
		ori = newPose.Orientation()
	}

	return s.arm.MoveToPosition(s.cancelCtx, spatialmath.NewPose(pt, ori), map[string]any{})
}

// rotatePose applies a rotation of deg degrees around the given body-frame
// axis (rx/ry/rz interpreted as the end-effector's current local X/Y/Z) by
// right-multiplying the rotation quaternion onto the pose's orientation. The
// pivot is the end-effector's current position, so the arm spins in place.
func rotatePose(pose spatialmath.Pose, axis string, deg float64) (spatialmath.Pose, error) {
	theta := deg * math.Pi / 180.0
	half := theta / 2.0
	cosHalf, sinHalf := math.Cos(half), math.Sin(half)

	var rotQ quat.Number
	switch axis {
	case "rx":
		rotQ = quat.Number{Real: cosHalf, Imag: sinHalf}
	case "ry":
		rotQ = quat.Number{Real: cosHalf, Jmag: sinHalf}
	case "rz":
		rotQ = quat.Number{Real: cosHalf, Kmag: sinHalf}
	default:
		return nil, fmt.Errorf("unknown rotation axis %q", axis)
	}

	currentQ := pose.Orientation().Quaternion()
	// Body-frame: q_new = q_current * q_rot (rotation axis is the body's
	// current local axis, not the world axis).
	newQ := quat.Mul(quat.Number{
		Real: currentQ.Real,
		Imag: currentQ.Imag,
		Jmag: currentQ.Jmag,
		Kmag: currentQ.Kmag,
	}, rotQ)

	mag := quat.Abs(newQ)
	if mag > 1e-10 {
		newQ = quat.Scale(1.0/mag, newQ)
	}

	w := math.Min(1.0, math.Max(-1.0, newQ.Real))
	theta2 := 2.0 * math.Acos(w)
	sinT := math.Sin(theta2 / 2.0)

	var ori spatialmath.Orientation
	if sinT < 1e-10 {
		ori = &spatialmath.R4AA{Theta: 0, RX: 1}
	} else {
		ori = &spatialmath.R4AA{
			Theta: theta2,
			RX:    newQ.Imag / sinT,
			RY:    newQ.Jmag / sinT,
			RZ:    newQ.Kmag / sinT,
		}
	}

	return spatialmath.NewPose(pose.Point(), ori), nil
}

func toFloat64(v any) (float64, bool) {
	switch n := v.(type) {
	case float64:
		return n, true
	case float32:
		return float64(n), true
	case int:
		return float64(n), true
	case int64:
		return float64(n), true
	}
	return 0, false
}
