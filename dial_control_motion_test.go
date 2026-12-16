package armpack

import (
	"context"
	"errors"
	"math"
	"sync"
	"testing"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/arm"
	rdkgrpc "go.viam.com/rdk/grpc"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
	generic "go.viam.com/rdk/services/generic"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/rdk/testutils/inject"
)

const floatTol = 1e-9

func almostEqual(a, b, tol float64) bool {
	return math.Abs(a-b) <= tol
}

// newTestService builds a dialControlMotion with the maps initialized and a
// test logger, but no arm — enough to exercise every routine that doesn't call
// the hardware (handleDialMove, accelMultiplier, advanceSmoothedCounts, the
// axis-mode commands).
func newTestService(t *testing.T, cfg *DialControlMotionConfig) *dialControlMotion {
	t.Helper()
	if cfg == nil {
		cfg = &DialControlMotionConfig{}
	}
	return &dialControlMotion{
		logger:          logging.NewTestLogger(t),
		cfg:             cfg,
		cancelCtx:       context.Background(),
		lastDial:        make(map[string]*float64),
		lastDirection:   make(map[string]float64),
		pendingMoves:    make(map[string]float64),
		pendingCounts:   make(map[string]int),
		smoothedCounts:  make(map[string]float64),
		axisMode:        axisModeTranslation,
		jogEnabled:      true,
		lastJogActivity: time.Now(),
		now:             time.Now,
	}
}

func TestIsRotationAxis(t *testing.T) {
	rotation := []string{"rx", "ry", "rz"}
	translation := []string{"x", "y", "z", "orientation", "", "RX"}
	for _, a := range rotation {
		if !isRotationAxis(a) {
			t.Errorf("isRotationAxis(%q) = false, want true", a)
		}
	}
	for _, a := range translation {
		if isRotationAxis(a) {
			t.Errorf("isRotationAxis(%q) = true, want false", a)
		}
	}
}

func TestConfigMaxPositionAndDrainInterval(t *testing.T) {
	if got := (&DialControlMotionConfig{}).maxPosition(); got != defaultMaxPos {
		t.Errorf("default maxPosition = %v, want %v", got, defaultMaxPos)
	}
	if got := (&DialControlMotionConfig{DialMaxPosition: 250}).maxPosition(); got != 250 {
		t.Errorf("configured maxPosition = %v, want 250", got)
	}
	if got := (&DialControlMotionConfig{}).drainInterval().Milliseconds(); got != int64(defaultDrainMs) {
		t.Errorf("default drainInterval = %dms, want %dms", got, defaultDrainMs)
	}
	if got := (&DialControlMotionConfig{DrainIntervalMs: 40}).drainInterval().Milliseconds(); got != 40 {
		t.Errorf("configured drainInterval = %dms, want 40ms", got)
	}
}

// TestConfigAccelResolution covers the three-way resolution shared by
// accelThresholdCount/MaxMultiplier/Exponent: rotation axes prefer their
// rotation override, else the translation value, else the default.
func TestConfigAccelResolution(t *testing.T) {
	tests := []struct {
		name             string
		cfg              *DialControlMotionConfig
		axis             string
		wantThr, wantMax float64
		wantExp          float64
	}{
		{"all defaults, translation", &DialControlMotionConfig{}, "x", defaultAccelThr, defaultAccelMax, defaultAccelExp},
		{"all defaults, rotation", &DialControlMotionConfig{}, "rx", defaultAccelThr, defaultAccelMax, defaultAccelExp},
		{
			"translation configured applies to translation axis",
			&DialControlMotionConfig{AccelThresholdCount: 3, AccelMaxMultiplier: 20, AccelExponent: 2},
			"y", 3, 20, 2,
		},
		{
			"translation configured also backs rotation axis when no rotation override",
			&DialControlMotionConfig{AccelThresholdCount: 3, AccelMaxMultiplier: 20, AccelExponent: 2},
			"rx", 3, 20, 2,
		},
		{
			"rotation override wins for rotation axis",
			&DialControlMotionConfig{
				AccelThresholdCount: 3, AccelMaxMultiplier: 20, AccelExponent: 2,
				AccelRotationThresholdCount: 5, AccelRotationMaxMultiplier: 30, AccelRotationExponent: 4,
			},
			"rz", 5, 30, 4,
		},
		{
			"rotation override does not leak into translation axis",
			&DialControlMotionConfig{
				AccelRotationThresholdCount: 5, AccelRotationMaxMultiplier: 30, AccelRotationExponent: 4,
			},
			"x", defaultAccelThr, defaultAccelMax, defaultAccelExp,
		},
	}
	for _, tt := range tests {
		t.Run(tt.name, func(t *testing.T) {
			if got := tt.cfg.accelThresholdCount(tt.axis); got != tt.wantThr {
				t.Errorf("accelThresholdCount(%q) = %v, want %v", tt.axis, got, tt.wantThr)
			}
			if got := tt.cfg.accelMaxMultiplier(tt.axis); got != tt.wantMax {
				t.Errorf("accelMaxMultiplier(%q) = %v, want %v", tt.axis, got, tt.wantMax)
			}
			if got := tt.cfg.accelExponent(tt.axis); got != tt.wantExp {
				t.Errorf("accelExponent(%q) = %v, want %v", tt.axis, got, tt.wantExp)
			}
		})
	}
}

// TestConfigAccelSmoothingAlpha covers the (0,1] range guard: out-of-range
// values fall through to the next source rather than being used.
func TestConfigAccelSmoothingAlpha(t *testing.T) {
	tests := []struct {
		name string
		cfg  *DialControlMotionConfig
		axis string
		want float64
	}{
		{"default", &DialControlMotionConfig{}, "x", defaultAccelAlpha},
		{"in-range translation", &DialControlMotionConfig{AccelSmoothingAlpha: 0.5}, "x", 0.5},
		{"alpha of 1 is allowed", &DialControlMotionConfig{AccelSmoothingAlpha: 1}, "x", 1},
		{"alpha above 1 rejected -> default", &DialControlMotionConfig{AccelSmoothingAlpha: 1.5}, "x", defaultAccelAlpha},
		{"alpha of 0 rejected -> default", &DialControlMotionConfig{AccelSmoothingAlpha: 0}, "x", defaultAccelAlpha},
		{"rotation override wins", &DialControlMotionConfig{AccelSmoothingAlpha: 0.5, AccelRotationSmoothingAlpha: 0.3}, "rx", 0.3},
		{"invalid rotation override falls back to translation", &DialControlMotionConfig{AccelSmoothingAlpha: 0.5, AccelRotationSmoothingAlpha: 2}, "rx", 0.5},
	}
	for _, tt := range tests {
		t.Run(tt.name, func(t *testing.T) {
			if got := tt.cfg.accelSmoothingAlpha(tt.axis); got != tt.want {
				t.Errorf("accelSmoothingAlpha(%q) = %v, want %v", tt.axis, got, tt.want)
			}
		})
	}
}

func TestConfigMoveMMAndDeg(t *testing.T) {
	full := &DialControlMotionConfig{
		DialMoveXMM: 2, DialMoveYMM: 3, DialMoveZMM: 4, DialMoveOrientationMM: 5,
		DialMoveRXDeg: 6, DialMoveRYDeg: 7, DialMoveRZDeg: 8,
	}
	mmCases := map[string]float64{"x": 2, "y": 3, "z": 4, "orientation": 5, "unknown": defaultMoveMM}
	for axis, want := range mmCases {
		if got := full.moveMM(axis); got != want {
			t.Errorf("moveMM(%q) = %v, want %v", axis, got, want)
		}
	}
	degCases := map[string]float64{"rx": 6, "ry": 7, "rz": 8, "x": defaultMoveDeg}
	for axis, want := range degCases {
		if got := full.moveDeg(axis); got != want {
			t.Errorf("moveDeg(%q) = %v, want %v", axis, got, want)
		}
	}
	// Unset fields fall back to the defaults.
	if got := (&DialControlMotionConfig{}).moveMM("x"); got != defaultMoveMM {
		t.Errorf("default moveMM(x) = %v, want %v", got, defaultMoveMM)
	}
	if got := (&DialControlMotionConfig{}).moveDeg("rz"); got != defaultMoveDeg {
		t.Errorf("default moveDeg(rz) = %v, want %v", got, defaultMoveDeg)
	}
}

func TestConfigValidate(t *testing.T) {
	if _, _, err := (&DialControlMotionConfig{}).Validate("p"); err == nil {
		t.Error("Validate with empty arm_name: expected error, got nil")
	}
	deps, _, err := (&DialControlMotionConfig{ArmName: "myarm"}).Validate("p")
	if err != nil {
		t.Fatalf("Validate with arm_name: unexpected error %v", err)
	}
	if len(deps) != 1 {
		t.Fatalf("Validate deps = %v, want exactly one (the arm)", deps)
	}
}

func TestToFloat64(t *testing.T) {
	tests := []struct {
		in     any
		want   float64
		wantOK bool
	}{
		{float64(3.5), 3.5, true},
		{float32(2), 2, true},
		{int(7), 7, true},
		{int64(9), 9, true},
		{"nope", 0, false},
		{nil, 0, false},
		{true, 0, false},
	}
	for _, tt := range tests {
		got, ok := toFloat64(tt.in)
		if ok != tt.wantOK || (ok && got != tt.want) {
			t.Errorf("toFloat64(%#v) = (%v, %v), want (%v, %v)", tt.in, got, ok, tt.want, tt.wantOK)
		}
	}
}

// TestAccelMultiplier exercises the clamp((smoothed/threshold)^exp, 1, max)
// curve with the default translation config (thr=1, exp=1.5, max=10).
func TestAccelMultiplier(t *testing.T) {
	s := newTestService(t, &DialControlMotionConfig{})
	tests := []struct {
		smoothed float64
		want     float64
	}{
		{0, 1},                // below threshold pins to 1
		{0.5, 1},              // still below
		{1, 1},                // exactly at threshold
		{2, math.Pow(2, 1.5)}, // ~2.828
		{4, 8},                // 4^1.5 = 8
		{9, 10},               // 27 capped at max
		{1000, 10},            // far past, capped
	}
	for _, tt := range tests {
		if got := s.accelMultiplier(tt.smoothed, "x"); !almostEqual(got, tt.want, 1e-6) {
			t.Errorf("accelMultiplier(%v) = %v, want %v", tt.smoothed, got, tt.want)
		}
	}

	// A rotation override caps rotation axes independently.
	sr := newTestService(t, &DialControlMotionConfig{AccelRotationMaxMultiplier: 3})
	if got := sr.accelMultiplier(1000, "rx"); got != 3 {
		t.Errorf("rotation accelMultiplier cap = %v, want 3", got)
	}
	if got := sr.accelMultiplier(1000, "x"); got != defaultAccelMax {
		t.Errorf("translation accelMultiplier cap = %v, want %v", got, defaultAccelMax)
	}
}

// TestAdvanceSmoothedCounts covers the EWMA ramp on active axes, decay on
// quiet axes, and pruning of tiny residuals. Alpha defaults to 0.4.
func TestAdvanceSmoothedCounts(t *testing.T) {
	s := newTestService(t, &DialControlMotionConfig{})

	// Ramp: first window with count 5 -> 0.4*5 + 0.6*0 = 2.0.
	s.advanceSmoothedCounts(map[string]int{"x": 5})
	if got := s.smoothedCounts["x"]; !almostEqual(got, 2.0, floatTol) {
		t.Fatalf("after 1 window smoothed[x] = %v, want 2.0", got)
	}
	// Second window, still count 5 -> 0.4*5 + 0.6*2.0 = 3.2 (ramps toward 5).
	s.advanceSmoothedCounts(map[string]int{"x": 5})
	if got := s.smoothedCounts["x"]; !almostEqual(got, 3.2, floatTol) {
		t.Fatalf("after 2 windows smoothed[x] = %v, want 3.2", got)
	}
	// Quiet window: x decays by (1-alpha) -> 0.6*3.2 = 1.92.
	s.advanceSmoothedCounts(map[string]int{})
	if got := s.smoothedCounts["x"]; !almostEqual(got, 1.92, floatTol) {
		t.Fatalf("after decay smoothed[x] = %v, want 1.92", got)
	}

	// Pruning: a residual that decays below 0.05 is deleted entirely.
	s.smoothedCounts["y"] = 0.08 // -> 0.6*0.08 = 0.048 < 0.05
	s.smoothedCounts["z"] = 0.1  // -> 0.6*0.1  = 0.06  >= 0.05, kept
	s.advanceSmoothedCounts(map[string]int{})
	if _, ok := s.smoothedCounts["y"]; ok {
		t.Errorf("smoothed[y] = %v, want pruned (absent)", s.smoothedCounts["y"])
	}
	if got, ok := s.smoothedCounts["z"]; !ok || !almostEqual(got, 0.06, floatTol) {
		t.Errorf("smoothed[z] = %v (present=%v), want 0.06", got, ok)
	}
}

func TestHandleDialMove_InitializesOnFirstReading(t *testing.T) {
	s := newTestService(t, &DialControlMotionConfig{})
	res, err := s.handleDialMove("x", 50.0)
	if err != nil {
		t.Fatalf("unexpected error: %v", err)
	}
	if res["status"] != "dial_initialized" {
		t.Errorf("status = %v, want dial_initialized", res["status"])
	}
	if len(s.pendingMoves) != 0 {
		t.Errorf("pendingMoves = %v, want empty on init", s.pendingMoves)
	}
}

func TestHandleDialMove_IncrementAndDecrement(t *testing.T) {
	s := newTestService(t, &DialControlMotionConfig{})
	if _, err := s.handleDialMove("x", 50.0); err != nil { // init
		t.Fatal(err)
	}

	res, err := s.handleDialMove("x", 51.0)
	if err != nil {
		t.Fatal(err)
	}
	if res["status"] != "queued" || res["step"].(float64) != defaultMoveMM {
		t.Errorf("increment: status=%v step=%v, want queued/%v", res["status"], res["step"], defaultMoveMM)
	}
	if got := s.pendingMoves["x"]; got != defaultMoveMM {
		t.Errorf("pending after +1 = %v, want %v", got, defaultMoveMM)
	}

	// A second detent in the same direction accumulates.
	if _, err := s.handleDialMove("x", 52.0); err != nil {
		t.Fatal(err)
	}
	if got := s.pendingMoves["x"]; got != 2*defaultMoveMM {
		t.Errorf("pending after +2 = %v, want %v", got, 2*defaultMoveMM)
	}

	// Reverse direction yields a negative step.
	res, err = s.handleDialMove("x", 51.0)
	if err != nil {
		t.Fatal(err)
	}
	if res["step"].(float64) != -defaultMoveMM {
		t.Errorf("decrement step = %v, want %v", res["step"], -defaultMoveMM)
	}
}

func TestHandleDialMove_NoChangeAwayFromBoundary(t *testing.T) {
	s := newTestService(t, &DialControlMotionConfig{})
	if _, err := s.handleDialMove("x", 50.0); err != nil { // init
		t.Fatal(err)
	}
	res, err := s.handleDialMove("x", 50.0) // same value, no prior direction
	if err != nil {
		t.Fatal(err)
	}
	if res["status"] != "no_change" {
		t.Errorf("status = %v, want no_change", res["status"])
	}
	if len(s.pendingMoves) != 0 {
		t.Errorf("pendingMoves = %v, want empty", s.pendingMoves)
	}
}

// TestHandleDialMove_Rollover verifies the wrap correction: a raw jump larger
// than half the range is reinterpreted as a short move across the 0/max seam.
func TestHandleDialMove_Rollover(t *testing.T) {
	// maxPos=100. 98 -> 1 is a raw delta of -97; corrected to +4 (wrapped up
	// past the max), so direction is positive and the detent count is 4.
	s := newTestService(t, &DialControlMotionConfig{})
	if _, err := s.handleDialMove("x", 98.0); err != nil {
		t.Fatal(err)
	}
	res, err := s.handleDialMove("x", 1.0)
	if err != nil {
		t.Fatal(err)
	}
	if res["step"].(float64) != defaultMoveMM {
		t.Errorf("rollover-up step = %v, want +%v (positive direction)", res["step"], defaultMoveMM)
	}
	if got := s.pendingCounts["x"]; got != 4 {
		t.Errorf("rollover detent count = %v, want 4", got)
	}

	// The mirror case: 2 -> 99 is raw +97, corrected to -4 (wrapped down).
	s2 := newTestService(t, &DialControlMotionConfig{})
	if _, err := s2.handleDialMove("x", 2.0); err != nil {
		t.Fatal(err)
	}
	res, err = s2.handleDialMove("x", 99.0)
	if err != nil {
		t.Fatal(err)
	}
	if res["step"].(float64) != -defaultMoveMM {
		t.Errorf("rollover-down step = %v, want -%v (negative direction)", res["step"], defaultMoveMM)
	}
}

// TestHandleDialMove_SaturationAtMax verifies that holding the dial against the
// upper limit (Stream Deck retransmits maxPos) keeps synthesizing detents in
// the last direction instead of stalling.
func TestHandleDialMove_SaturationAtMax(t *testing.T) {
	s := newTestService(t, &DialControlMotionConfig{})
	if _, err := s.handleDialMove("x", 99.0); err != nil { // init
		t.Fatal(err)
	}
	if _, err := s.handleDialMove("x", 100.0); err != nil { // move to max, direction +1
		t.Fatal(err)
	}
	res, err := s.handleDialMove("x", 100.0) // held at max, same value
	if err != nil {
		t.Fatal(err)
	}
	if res["status"] != "queued" || res["step"].(float64) != defaultMoveMM {
		t.Errorf("held-at-max: status=%v step=%v, want queued/+%v", res["status"], res["step"], defaultMoveMM)
	}
}

func TestHandleDialMove_RotationModeRoutesAxis(t *testing.T) {
	s := newTestService(t, &DialControlMotionConfig{})
	s.axisMode = axisModeRotation
	res, err := s.handleDialMove("x", 50.0) // should be routed to rx
	if err != nil {
		t.Fatal(err)
	}
	if res["axis"] != "rx" {
		t.Errorf("rotation-mode axis = %v, want rx", res["axis"])
	}
}

func TestHandleDialMove_InvalidValue(t *testing.T) {
	s := newTestService(t, &DialControlMotionConfig{})
	if _, err := s.handleDialMove("x", "not-a-number"); err == nil {
		t.Error("expected error for non-numeric dial value, got nil")
	}
}

// TestHandleDialMove_ZeroBoundaryBounce covers the case where the dial sits at
// the lower limit and Stream Deck reports it bouncing back up: motion continues
// in the last (downward) direction rather than reversing.
func TestHandleDialMove_ZeroBoundaryBounce(t *testing.T) {
	s := newTestService(t, &DialControlMotionConfig{})
	if _, err := s.handleDialMove("x", 1.0); err != nil { // init at 1
		t.Fatal(err)
	}
	if _, err := s.handleDialMove("x", 0.0); err != nil { // down to 0, direction -1
		t.Fatal(err)
	}
	res, err := s.handleDialMove("x", 1.0) // bounces back to 1 while pinned at floor
	if err != nil {
		t.Fatal(err)
	}
	if res["step"].(float64) != -defaultMoveMM {
		t.Errorf("zero-bounce step = %v, want -%v (continue downward)", res["step"], defaultMoveMM)
	}
}

func TestRotatePose_PreservesPositionAndUnknownAxis(t *testing.T) {
	start := spatialmath.NewPose(r3.Vector{X: 10, Y: 20, Z: 30}, &spatialmath.R4AA{Theta: 0, RX: 1})

	got, err := rotatePose(start, "rx", 90)
	if err != nil {
		t.Fatalf("unexpected error: %v", err)
	}
	if d := got.Point().Sub(start.Point()).Norm(); d > floatTol {
		t.Errorf("position moved by %.6f mm, want 0 (rotation pivots in place)", d)
	}

	if _, err := rotatePose(start, "rw", 90); err == nil {
		t.Error("expected error for unknown rotation axis, got nil")
	}
}

func TestRotatePose_NinetyDegreesAboutX(t *testing.T) {
	start := spatialmath.NewPose(r3.Vector{}, &spatialmath.R4AA{Theta: 0, RX: 1})
	got, err := rotatePose(start, "rx", 90)
	if err != nil {
		t.Fatal(err)
	}
	aa := got.Orientation().AxisAngles()
	if !almostEqual(aa.Theta, math.Pi/2, 1e-6) {
		t.Errorf("rotation angle = %.6f rad, want %.6f (90°)", aa.Theta, math.Pi/2)
	}
	// Axis should be +X.
	if !almostEqual(aa.RX, 1, 1e-6) || !almostEqual(aa.RY, 0, 1e-6) || !almostEqual(aa.RZ, 0, 1e-6) {
		t.Errorf("rotation axis = (%.4f, %.4f, %.4f), want (1, 0, 0)", aa.RX, aa.RY, aa.RZ)
	}
}

func TestRotatePose_ZeroDegreesIsIdentity(t *testing.T) {
	start := spatialmath.NewPose(r3.Vector{X: 1, Y: 2, Z: 3}, &spatialmath.R4AA{Theta: 0, RX: 1})
	got, err := rotatePose(start, "rz", 0)
	if err != nil {
		t.Fatal(err)
	}
	if aa := got.Orientation().AxisAngles(); math.Abs(aa.Theta) > 1e-6 {
		t.Errorf("zero-degree rotation produced angle %.6f rad, want ~0", aa.Theta)
	}
}

func TestAxisModeCommands(t *testing.T) {
	s := newTestService(t, &DialControlMotionConfig{})

	// toggle flips translation -> rotation -> translation.
	res, _ := s.toggleAxisMode()
	if res["axis_mode"] != axisModeRotation {
		t.Errorf("after 1st toggle = %v, want rotation", res["axis_mode"])
	}
	res, _ = s.toggleAxisMode()
	if res["axis_mode"] != axisModeTranslation {
		t.Errorf("after 2nd toggle = %v, want translation", res["axis_mode"])
	}

	// set accepts the two valid modes and rejects anything else.
	if _, err := s.setAxisMode(axisModeRotation); err != nil {
		t.Errorf("setAxisMode(rotation) unexpected error: %v", err)
	}
	if s.axisMode != axisModeRotation {
		t.Errorf("axisMode = %v after set, want rotation", s.axisMode)
	}
	if _, err := s.setAxisMode("sideways"); err == nil {
		t.Error("setAxisMode(sideways) expected error, got nil")
	}
	if _, err := s.setAxisMode(42); err == nil {
		t.Error("setAxisMode(non-string) expected error, got nil")
	}
}

// TestDoCommand covers the command dispatch: the three axis-mode
// commands, a dial move, and the unknown-command fallthrough. None of
// these paths touch the arm.
func TestDoCommand(t *testing.T) {
	ctx := context.Background()

	s := newTestService(t, &DialControlMotionConfig{})
	res, err := s.DoCommand(ctx, map[string]any{"toggle_axis_mode": true})
	if err != nil || res["axis_mode"] != axisModeRotation {
		t.Errorf("toggle_axis_mode = (%v, %v), want rotation", res, err)
	}

	res, err = s.DoCommand(ctx, map[string]any{"set_axis_mode": axisModeTranslation})
	if err != nil || res["axis_mode"] != axisModeTranslation {
		t.Errorf("set_axis_mode = (%v, %v), want translation", res, err)
	}

	res, err = s.DoCommand(ctx, map[string]any{"get_axis_mode": true})
	if err != nil || res["axis_mode"] != axisModeTranslation {
		t.Errorf("get_axis_mode = (%v, %v), want translation", res, err)
	}

	res, err = s.DoCommand(ctx, map[string]any{"dial_move_x": 50.0})
	if err != nil || res["status"] != "dial_initialized" {
		t.Errorf("dial_move_x = (%v, %v), want dial_initialized", res, err)
	}

	if _, err := s.DoCommand(ctx, map[string]any{"nonsense": 1}); err == nil {
		t.Error("unknown command should return an error")
	}
}

// TestFlushMoves_Translation checks that accumulated translation deltas are
// scaled by their per-axis multiplier and applied to the arm's current point.
// The "orientation" axis moves along the current orientation vector (+Z for an
// identity pose).
func TestFlushMoves_Translation(t *testing.T) {
	s := newTestService(t, &DialControlMotionConfig{})
	start := spatialmath.NewPose(r3.Vector{X: 10, Y: 20, Z: 30}, &spatialmath.R4AA{Theta: 0, RX: 1})

	var captured spatialmath.Pose
	s.arm = &inject.Arm{
		EndPositionFunc: func(context.Context, map[string]any) (spatialmath.Pose, error) {
			return start, nil
		},
		MoveToPositionFunc: func(_ context.Context, to spatialmath.Pose, _ map[string]any) error {
			captured = to
			return nil
		},
	}

	// x: +2 × 3 = +6; orientation: +5 along +Z; y untouched.
	err := s.flushMoves(
		map[string]float64{"x": 2, "orientation": 5},
		map[string]float64{"x": 3},
	)
	if err != nil {
		t.Fatalf("flushMoves error: %v", err)
	}
	if captured == nil {
		t.Fatal("MoveToPosition was not called")
	}
	pt := captured.Point()
	if !almostEqual(pt.X, 16, 1e-6) {
		t.Errorf("x = %v, want 16 (10 + 2×3)", pt.X)
	}
	if !almostEqual(pt.Y, 20, 1e-6) {
		t.Errorf("y = %v, want 20 (unchanged)", pt.Y)
	}
	if !almostEqual(pt.Z, 35, 1e-6) {
		t.Errorf("z = %v, want 35 (30 + orientation move of 5 along +Z)", pt.Z)
	}
}

// TestFlushMoves_Rotation checks that a rotation-axis delta is composed onto the
// orientation while the position pivots in place.
func TestFlushMoves_Rotation(t *testing.T) {
	s := newTestService(t, &DialControlMotionConfig{})
	start := spatialmath.NewPose(r3.Vector{X: 1, Y: 2, Z: 3}, &spatialmath.R4AA{Theta: 0, RX: 1})

	var captured spatialmath.Pose
	s.arm = &inject.Arm{
		EndPositionFunc: func(context.Context, map[string]any) (spatialmath.Pose, error) {
			return start, nil
		},
		MoveToPositionFunc: func(_ context.Context, to spatialmath.Pose, _ map[string]any) error {
			captured = to
			return nil
		},
	}

	if err := s.flushMoves(map[string]float64{"rx": 90}, nil); err != nil {
		t.Fatalf("flushMoves error: %v", err)
	}
	if captured == nil {
		t.Fatal("MoveToPosition was not called")
	}
	if d := captured.Point().Sub(start.Point()).Norm(); d > 1e-6 {
		t.Errorf("position moved by %.6f mm, want 0 (rotation pivots in place)", d)
	}
	if aa := captured.Orientation().AxisAngles(); !almostEqual(aa.Theta, math.Pi/2, 1e-6) {
		t.Errorf("orientation angle = %.6f rad, want %.6f (90°)", aa.Theta, math.Pi/2)
	}
}

func TestFlushMoves_EndPositionError(t *testing.T) {
	s := newTestService(t, &DialControlMotionConfig{})
	s.arm = &inject.Arm{
		EndPositionFunc: func(context.Context, map[string]any) (spatialmath.Pose, error) {
			return nil, errors.New("arm unreachable")
		},
	}
	if err := s.flushMoves(map[string]float64{"x": 1}, nil); err == nil {
		t.Error("flushMoves should propagate an EndPosition error, got nil")
	}
}

// TestLifecycle covers the resource-contract methods: Name returns the stored
// name, Status reports the jog and axis state, and Close cancels the context
// the drain loop selects on.
func TestLifecycle(t *testing.T) {
	s := newTestService(t, &DialControlMotionConfig{})
	ctx, cancel := context.WithCancel(context.Background())
	s.cancelCtx = ctx
	s.cancelFunc = cancel

	if s.Name() != s.name {
		t.Errorf("Name() = %v, want %v", s.Name(), s.name)
	}
	st, err := s.Status(context.Background())
	if err != nil || st["jog_enabled"] != true || st["axis_mode"] != axisModeTranslation {
		t.Errorf("Status() = (%v, %v), want jog_enabled true and axis_mode translation", st, err)
	}
	if err := s.Close(context.Background()); err != nil {
		t.Fatalf("Close() error: %v", err)
	}
	select {
	case <-ctx.Done():
	default:
		t.Error("Close() did not cancel cancelCtx")
	}
}

// newJogTestService builds the service through its constructor, as the module
// does, with an injected arm and, when deck is non-nil, a stream deck.
func newJogTestService(t *testing.T, cfg *DialControlMotionConfig, deck resource.Resource) *dialControlMotion {
	t.Helper()
	a, _ := fakeManualArm()
	deps := resource.Dependencies{arm.Named(cfg.ArmName): a}
	if deck != nil {
		deps[deck.Name()] = deck
	}
	res, err := newDialControlMotion(context.Background(), deps, resource.Config{
		Name:                "dial-control",
		API:                 generic.API,
		Model:               DialControlMotion,
		ConvertedAttributes: cfg,
	}, logging.NewTestLogger(t))
	if err != nil {
		t.Fatalf("newDialControlMotion: %v", err)
	}
	s := res.(*dialControlMotion)
	t.Cleanup(func() { _ = s.Close(context.Background()) })
	return s
}

// TestJogStartsOff checks that a newly built service ignores dial turns until
// the jog wheels are switched on.
func TestJogStartsOff(t *testing.T) {
	s := newJogTestService(t, &DialControlMotionConfig{ArmName: "arm"}, nil)
	st, err := s.Status(context.Background())
	if err != nil || st["jog_enabled"] != false {
		t.Fatalf("Status() = (%v, %v), want jog_enabled false", st, err)
	}
	for _, v := range []float64{50, 51, 52} {
		res, err := s.DoCommand(context.Background(), map[string]any{"dial_move_x": v})
		if err != nil || res["status"] != "jog_disabled" {
			t.Errorf("dial_move_x %v = (%v, %v), want jog_disabled", v, res, err)
		}
	}
	s.pendingMu.Lock()
	defer s.pendingMu.Unlock()
	if len(s.pendingMoves) != 0 {
		t.Errorf("pendingMoves = %v while off, want empty", s.pendingMoves)
	}
}

func TestJogCommands(t *testing.T) {
	ctx := context.Background()
	s := newTestService(t, &DialControlMotionConfig{})
	s.arm, _ = fakeManualArm()
	s.jogEnabled = false

	res, err := s.DoCommand(ctx, map[string]any{"toggle_jog": true})
	if err != nil || res["jog_enabled"] != true {
		t.Errorf("toggle_jog from off = (%v, %v), want on", res, err)
	}
	res, err = s.DoCommand(ctx, map[string]any{"toggle_jog": true})
	if err != nil || res["jog_enabled"] != false {
		t.Errorf("toggle_jog from on = (%v, %v), want off", res, err)
	}
	res, err = s.DoCommand(ctx, map[string]any{"set_jog_enabled": true})
	if err != nil || res["jog_enabled"] != true {
		t.Errorf("set_jog_enabled true = (%v, %v), want on", res, err)
	}
	res, err = s.DoCommand(ctx, map[string]any{"get_jog_enabled": true})
	if err != nil || res["jog_enabled"] != true {
		t.Errorf("get_jog_enabled = (%v, %v), want on", res, err)
	}
	if _, err := s.DoCommand(ctx, map[string]any{"set_jog_enabled": "yes"}); err == nil {
		t.Error("set_jog_enabled with a string: expected error, got nil")
	}
	res, err = s.DoCommand(ctx, map[string]any{"set_jog_enabled": false})
	if err != nil || res["jog_enabled"] != false {
		t.Errorf("set_jog_enabled false = (%v, %v), want off", res, err)
	}
}

// TestJogOffDropsPending checks that switching off discards turns waiting for
// the next flush.
func TestJogOffDropsPending(t *testing.T) {
	s := newTestService(t, &DialControlMotionConfig{})
	s.pendingMoves["x"] = 3
	s.pendingCounts["x"] = 3
	s.setJogEnabled(false, "set")
	if len(s.pendingMoves) != 0 || len(s.pendingCounts) != 0 {
		t.Errorf("after switching off, pending = %v / %v, want empty", s.pendingMoves, s.pendingCounts)
	}
}

// TestJogOnMeasuresFromCurrentDial checks that turns while off are tracked but
// not replayed: the first turn after switching on is one detent from where the
// dial was left.
func TestJogOnMeasuresFromCurrentDial(t *testing.T) {
	s := newTestService(t, &DialControlMotionConfig{})
	s.jogEnabled = false
	for _, v := range []float64{50, 70, 90} {
		if res, _ := s.handleDialMove("x", v); res["status"] != "jog_disabled" {
			t.Fatalf("turn to %v while off = %v, want jog_disabled", v, res)
		}
	}
	s.setJogEnabled(true, "set")
	res, err := s.handleDialMove("x", 89.0)
	if err != nil || res["status"] != "queued" {
		t.Fatalf("first turn after switching on = (%v, %v), want queued", res, err)
	}
	if got := s.pendingMoves["x"]; got != -defaultMoveMM {
		t.Errorf("pending x = %v, want one step back (%v)", got, -defaultMoveMM)
	}
}

// TestJogIdleOff checks the idle switch-off against a fake clock.
func TestJogIdleOff(t *testing.T) {
	start := time.Date(2026, 12, 7, 9, 0, 0, 0, time.UTC)
	for _, tc := range []struct {
		name     string
		idleSec  float64
		turnAt   time.Duration // a dial turn at this offset; 0 for none
		checkAt  time.Duration
		wantOnAt bool
	}{
		{name: "default keeps on just under 5 minutes", checkAt: 299 * time.Second, wantOnAt: true},
		{name: "default switches off at 5 minutes", checkAt: 300 * time.Second, wantOnAt: false},
		{name: "a turn restarts the wait", turnAt: 200 * time.Second, checkAt: 300 * time.Second, wantOnAt: true},
		{name: "a turn's wait still runs out", turnAt: 200 * time.Second, checkAt: 500 * time.Second, wantOnAt: false},
		{name: "configured idle time", idleSec: 30, checkAt: 30 * time.Second, wantOnAt: false},
		{name: "negative never switches off", idleSec: -1, checkAt: 24 * time.Hour, wantOnAt: true},
	} {
		t.Run(tc.name, func(t *testing.T) {
			now := start
			s := newTestService(t, &DialControlMotionConfig{JogIdleOffSec: tc.idleSec})
			s.now = func() time.Time { return now }
			s.jogEnabled = false
			s.setJogEnabled(true, "set")
			if tc.turnAt != 0 {
				now = start.Add(tc.turnAt)
				if _, err := s.handleDialMove("x", 10.0); err != nil {
					t.Fatal(err)
				}
				if res, _ := s.handleDialMove("x", 11.0); res["status"] != "queued" {
					t.Fatalf("turn = %v, want queued", res)
				}
			}
			now = start.Add(tc.checkAt)
			s.switchOffIfIdle()
			if s.jogEnabled != tc.wantOnAt {
				t.Errorf("jog_enabled at %v = %v, want %v", tc.checkAt, s.jogEnabled, tc.wantOnAt)
			}
		})
	}
}

// TestJogIdleOffIgnoresTurnsWhileOff checks that turns while off do not count
// as activity.
func TestJogIdleOffIgnoresTurnsWhileOff(t *testing.T) {
	now := time.Date(2026, 12, 7, 9, 0, 0, 0, time.UTC)
	s := newTestService(t, &DialControlMotionConfig{})
	s.now = func() time.Time { return now }
	s.jogEnabled = false
	before := s.lastJogActivity
	now = now.Add(time.Minute)
	_, _ = s.handleDialMove("x", 10.0)
	_, _ = s.handleDialMove("x", 11.0)
	if !s.lastJogActivity.Equal(before) {
		t.Errorf("lastJogActivity = %v after turns while off, want unchanged (%v)", s.lastJogActivity, before)
	}
}

// TestDrainLoopRespectsJog runs the drain loop and checks that pending turns
// reach the arm only while the jog wheels are on.
func TestDrainLoopRespectsJog(t *testing.T) {
	for _, on := range []bool{false, true} {
		t.Run(jogWord(on), func(t *testing.T) {
			s := newTestService(t, &DialControlMotionConfig{DrainIntervalMs: 1})
			var mu sync.Mutex
			moves := 0
			s.arm = &inject.Arm{
				EndPositionFunc: func(context.Context, map[string]any) (spatialmath.Pose, error) {
					return spatialmath.NewZeroPose(), nil
				},
				MoveToPositionFunc: func(context.Context, spatialmath.Pose, map[string]any) error {
					mu.Lock()
					moves++
					mu.Unlock()
					return nil
				},
			}
			s.jogEnabled = on
			s.pendingMoves["x"] = 1
			s.pendingCounts["x"] = 1
			s.smoothedCounts["x"] = 4

			ctx, cancel := context.WithCancel(context.Background())
			s.cancelCtx = ctx
			var wg sync.WaitGroup
			wg.Add(1)
			go func() {
				defer wg.Done()
				s.drainLoop()
			}()
			time.Sleep(50 * time.Millisecond)
			cancel()
			wg.Wait()

			mu.Lock()
			defer mu.Unlock()
			if on && moves != 1 {
				t.Errorf("moves while on = %d, want 1", moves)
			}
			if !on {
				if moves != 0 {
					t.Errorf("moves while off = %d, want 0", moves)
				}
				if len(s.smoothedCounts) != 0 {
					t.Errorf("smoothedCounts while off = %v, want cleared", s.smoothedCounts)
				}
			}
		})
	}
}

func TestConfigValidateStreamDeck(t *testing.T) {
	cfg := &DialControlMotionConfig{ArmName: "arm", StreamDeckName: "deck"}
	if _, _, err := cfg.Validate("p"); err == nil {
		t.Error("stream_deck_name without jog_key or axis_key: expected error, got nil")
	}
	cfg.JogKey = "2"
	req, opt, err := cfg.Validate("p")
	if err != nil {
		t.Fatalf("Validate: %v", err)
	}
	if len(req) != 1 {
		t.Errorf("required deps = %v, want only the arm", req)
	}
	if want := generic.Named("deck").String(); len(opt) != 1 || opt[0] != want {
		t.Errorf("optional deps = %v, want [%s]", opt, want)
	}
}

// fakeDeck records the update_display payloads it is sent and fails while err
// is set.
type fakeDeck struct {
	*inject.GenericService
	mu      sync.Mutex
	updates []map[string]any
	err     error
}

func newFakeDeck() *fakeDeck {
	d := &fakeDeck{GenericService: inject.NewGenericService("deck")}
	d.DoFunc = func(_ context.Context, cmd map[string]any) (map[string]any, error) {
		d.mu.Lock()
		defer d.mu.Unlock()
		if d.err != nil {
			return nil, d.err
		}
		d.updates = append(d.updates, cmd["update_display"].(map[string]any))
		return map[string]any{}, nil
	}
	return d
}

func (d *fakeDeck) sent() []map[string]any {
	d.mu.Lock()
	defer d.mu.Unlock()
	return append([]map[string]any(nil), d.updates...)
}

func sentPaint(update map[string]any, key string) map[string]any {
	return update["keys"].(map[string]any)[key].(map[string]any)
}

// TestPaintJogKey checks what the jog key is sent and when, against a fake
// clock.
func TestPaintJogKey(t *testing.T) {
	now := time.Date(2026, 12, 7, 9, 0, 0, 0, time.UTC)
	deck := newFakeDeck()
	logger, logs := logging.NewObservedTestLogger(t)
	s := newTestService(t, &DialControlMotionConfig{StreamDeckName: "deck", JogKey: "2"})
	s.logger = logger
	s.deck = deck
	s.deckKeys = []*deckKey{{key: "2", what: "jog state", paint: s.jogKeyPaint}}
	s.now = func() time.Time { return now }
	s.jogEnabled = false

	s.paintDeckKeys()
	sent := deck.sent()
	if len(sent) != 1 {
		t.Fatalf("first paint sent %d updates, want 1", len(sent))
	}
	if p := sentPaint(sent[0], "2"); p["text"] != "Jog off" || p["color"] != "gray" {
		t.Errorf("off paint = %v, want Jog off / gray", p)
	}

	now = now.Add(10 * time.Second)
	s.paintDeckKeys()
	if n := len(deck.sent()); n != 1 {
		t.Errorf("unchanged state within the repaint interval sent %d updates, want still 1", n)
	}

	s.setJogEnabled(true, "set")
	s.paintDeckKeys()
	sent = deck.sent()
	if len(sent) != 2 {
		t.Fatalf("after switching on sent %d updates, want 2", len(sent))
	}
	if p := sentPaint(sent[1], "2"); p["text"] != "Jog on" || p["color"] != "green" {
		t.Errorf("on paint = %v, want Jog on / green", p)
	}

	now = now.Add(deckKeyRepaintEvery)
	s.paintDeckKeys()
	if n := len(deck.sent()); n != 3 {
		t.Errorf("after the repaint interval sent %d updates, want 3", n)
	}

	// A failing deck is logged once and retried on every check.
	deck.mu.Lock()
	deck.err = errors.New("deck unplugged")
	deck.mu.Unlock()
	s.setJogEnabled(false, "set")
	s.paintDeckKeys()
	s.paintDeckKeys()
	if n := logs.FilterMessage("cannot show the jog state on the stream deck").Len(); n != 1 {
		t.Errorf("deck error logged %d times, want 1", n)
	}
	deck.mu.Lock()
	deck.err = nil
	deck.mu.Unlock()
	s.paintDeckKeys()
	sent = deck.sent()
	if p := sentPaint(sent[len(sent)-1], "2"); p["text"] != "Jog off" {
		t.Errorf("paint after the deck recovered = %v, want Jog off", p)
	}
}

// TestJogKeyLoopPaintsOnStartAndChange runs the service with a deck and checks
// that the key is painted off at startup and on as soon as it is switched on.
func TestJogKeyLoopPaintsOnStartAndChange(t *testing.T) {
	deck := newFakeDeck()
	s := newJogTestService(t, &DialControlMotionConfig{ArmName: "arm", StreamDeckName: "deck", JogKey: "jog"}, deck)

	waitForPaint := func(text string) {
		t.Helper()
		deadline := time.Now().Add(time.Second)
		for time.Now().Before(deadline) {
			if sent := deck.sent(); len(sent) > 0 && sentPaint(sent[len(sent)-1], "jog")["text"] == text {
				return
			}
			time.Sleep(5 * time.Millisecond)
		}
		t.Fatalf("the jog key never showed %q; sent %v", text, deck.sent())
	}
	waitForPaint("Jog off")
	if _, err := s.DoCommand(context.Background(), map[string]any{"toggle_jog": true}); err != nil {
		t.Fatal(err)
	}
	waitForPaint("Jog on")
}

// TestJogMissingDeck checks that a configured deck that is not available
// leaves the jog wheels working without a display.
func TestJogMissingDeck(t *testing.T) {
	s := newJogTestService(t, &DialControlMotionConfig{ArmName: "arm", StreamDeckName: "deck", JogKey: "2"}, nil)
	if s.deck != nil {
		t.Fatal("deck set although none was provided")
	}
	if res, err := s.DoCommand(context.Background(), map[string]any{"toggle_jog": true}); err != nil || res["jog_enabled"] != true {
		t.Errorf("toggle_jog without a deck = (%v, %v), want on", res, err)
	}
}

func TestConfigValidateAxisKeyOnly(t *testing.T) {
	cfg := &DialControlMotionConfig{ArmName: "arm", StreamDeckName: "deck", AxisKey: "3"}
	_, opt, err := cfg.Validate("p")
	if err != nil {
		t.Fatalf("Validate with only axis_key: %v", err)
	}
	if len(opt) != 1 {
		t.Errorf("optional deps = %v, want the deck", opt)
	}
}

// TestPaintAxisKey checks what the axis key is sent for each mode.
func TestPaintAxisKey(t *testing.T) {
	deck := newFakeDeck()
	s := newTestService(t, &DialControlMotionConfig{StreamDeckName: "deck", AxisKey: "3"})
	s.deck = deck
	s.deckKeys = []*deckKey{{key: "3", what: "axis mode", paint: s.axisKeyPaint}}

	s.paintDeckKeys()
	if _, err := s.toggleAxisMode(); err != nil {
		t.Fatal(err)
	}
	s.paintDeckKeys()
	if _, err := s.setAxisMode(axisModeTranslation); err != nil {
		t.Fatal(err)
	}
	s.paintDeckKeys()

	sent := deck.sent()
	want := [][2]string{{"Move XYZ", "sandybrown"}, {"Rotate", "teal"}, {"Move XYZ", "sandybrown"}}
	if len(sent) != len(want) {
		t.Fatalf("sent %d updates, want %d: %v", len(sent), len(want), sent)
	}
	for i, w := range want {
		if p := sentPaint(sent[i], "3"); p["text"] != w[0] || p["color"] != w[1] {
			t.Errorf("update %d = %v, want %s / %s", i, p, w[0], w[1])
		}
	}
}

// TestPaintDeckKeysSeparately checks that a key the deck refuses does not hold
// back the other key.
func TestPaintDeckKeysSeparately(t *testing.T) {
	deck := newFakeDeck()
	deck.DoFunc = func(_ context.Context, cmd map[string]any) (map[string]any, error) {
		update := cmd["update_display"].(map[string]any)
		if _, bad := update["keys"].(map[string]any)["missing"]; bad {
			return nil, errors.New("no key named missing")
		}
		deck.mu.Lock()
		defer deck.mu.Unlock()
		deck.updates = append(deck.updates, update)
		return map[string]any{}, nil
	}
	s := newTestService(t, &DialControlMotionConfig{StreamDeckName: "deck", JogKey: "missing", AxisKey: "3"})
	s.deck = deck
	s.deckKeys = []*deckKey{
		{key: "missing", what: "jog state", paint: s.jogKeyPaint},
		{key: "3", what: "axis mode", paint: s.axisKeyPaint},
	}
	s.paintDeckKeys()
	sent := deck.sent()
	if len(sent) != 1 || sentPaint(sent[0], "3")["text"] != "Move XYZ" {
		t.Errorf("sent %v, want only the axis key", sent)
	}
}

// TestDeckKeyLoopRepaintsAxisKeyOnToggle runs the service with both keys and
// checks that toggling the axis mode repaints the axis key at once.
func TestDeckKeyLoopRepaintsAxisKeyOnToggle(t *testing.T) {
	deck := newFakeDeck()
	s := newJogTestService(t, &DialControlMotionConfig{ArmName: "arm", StreamDeckName: "deck", JogKey: "jog", AxisKey: "axis"}, deck)

	lastFor := func(key string) string {
		sent := deck.sent()
		for i := len(sent) - 1; i >= 0; i-- {
			if p, ok := sent[i]["keys"].(map[string]any)[key]; ok {
				return p.(map[string]any)["text"].(string)
			}
		}
		return ""
	}
	waitFor := func(key, text string) {
		t.Helper()
		deadline := time.Now().Add(500 * time.Millisecond)
		for time.Now().Before(deadline) {
			if lastFor(key) == text {
				return
			}
			time.Sleep(5 * time.Millisecond)
		}
		t.Fatalf("key %q never showed %q; sent %v", key, text, deck.sent())
	}
	waitFor("jog", "Jog off")
	waitFor("axis", "Move XYZ")
	if _, err := s.DoCommand(context.Background(), map[string]any{"toggle_axis_mode": true}); err != nil {
		t.Fatal(err)
	}
	waitFor("axis", "Rotate")
}

// fakeManualArm is an injected arm whose manual mode is held in the returned
// bool.
func fakeManualArm() (*inject.Arm, *bool) {
	manual := false
	a := inject.NewArm("arm")
	a.ManualModeFunc = func(context.Context, map[string]any) (bool, error) { return manual, nil }
	a.SetManualModeFunc = func(_ context.Context, on bool, enabledFor time.Duration, _ map[string]any) error {
		if enabledFor != 0 {
			return errors.New("unexpected enabledFor")
		}
		manual = on
		return nil
	}
	return a, &manual
}

func TestManualModeCommands(t *testing.T) {
	ctx := context.Background()
	s := newTestService(t, &DialControlMotionConfig{})
	a, manual := fakeManualArm()
	s.arm = a

	res, err := s.DoCommand(ctx, map[string]any{"toggle_manual_mode": true})
	if err != nil || res["manual_mode"] != true || !*manual {
		t.Fatalf("toggle_manual_mode from off = (%v, %v), arm %v; want on", res, err, *manual)
	}
	if s.jogEnabled {
		t.Error("entering manual mode left the jog wheels on")
	}
	res, err = s.DoCommand(ctx, map[string]any{"get_manual_mode": true})
	if err != nil || res["manual_mode"] != true {
		t.Errorf("get_manual_mode = (%v, %v), want on", res, err)
	}
	res, err = s.DoCommand(ctx, map[string]any{"toggle_manual_mode": true})
	if err != nil || res["manual_mode"] != false || *manual {
		t.Errorf("toggle_manual_mode from on = (%v, %v), arm %v; want off", res, err, *manual)
	}
	res, err = s.DoCommand(ctx, map[string]any{"set_manual_mode": true})
	if err != nil || !*manual {
		t.Errorf("set_manual_mode true = (%v, %v), arm %v; want on", res, err, *manual)
	}
	if _, err := s.DoCommand(ctx, map[string]any{"set_manual_mode": "on"}); err == nil {
		t.Error("set_manual_mode with a string: expected error, got nil")
	}
}

// TestManualModeArmRefuses checks that an arm refusing manual mode (for
// example while it is moving) returns the error and leaves the jog wheels off.
func TestManualModeArmRefuses(t *testing.T) {
	s := newTestService(t, &DialControlMotionConfig{})
	a := inject.NewArm("arm")
	a.SetManualModeFunc = func(context.Context, bool, time.Duration, map[string]any) error {
		return errors.New("cannot enter manual mode: a motion is in progress")
	}
	s.arm = a
	if _, err := s.DoCommand(context.Background(), map[string]any{"set_manual_mode": true}); err == nil {
		t.Fatal("set_manual_mode while the arm refuses: expected error, got nil")
	}
	if s.jogEnabled {
		t.Error("jog wheels still on after asking for manual mode")
	}
}

func TestPaintManualKey(t *testing.T) {
	deck := newFakeDeck()
	s := newTestService(t, &DialControlMotionConfig{StreamDeckName: "deck", ManualKey: "2"})
	a, manual := fakeManualArm()
	s.arm = a
	s.deck = deck
	s.deckKeys = []*deckKey{{key: "2", what: "manual mode", paint: s.manualKeyPaint}}

	s.paintDeckKeys()
	*manual = true // changed outside the service, as from the app
	s.paintDeckKeys()
	a.ManualModeFunc = func(context.Context, map[string]any) (bool, error) { return false, errors.New("arm unreachable") }
	s.paintDeckKeys()

	sent := deck.sent()
	want := [][2]string{{"Manual mode off", "gray"}, {"Manual mode on", "darkgoldenrod"}, {"Manual mode ?", "dimgray"}}
	if len(sent) != len(want) {
		t.Fatalf("sent %d updates, want %d: %v", len(sent), len(want), sent)
	}
	for i, w := range want {
		if p := sentPaint(sent[i], "2"); p["text"] != w[0] || p["color"] != w[1] {
			t.Errorf("update %d = %v, want %s / %s", i, p, w[0], w[1])
		}
	}
}

func TestConfigValidateManualKeyOnly(t *testing.T) {
	cfg := &DialControlMotionConfig{ArmName: "arm", StreamDeckName: "deck", ManualKey: "2"}
	if _, _, err := cfg.Validate("p"); err != nil {
		t.Fatalf("Validate with only manual_key: %v", err)
	}
}

func TestJogOnLeavesManualMode(t *testing.T) {
	ctx := context.Background()
	s := newTestService(t, &DialControlMotionConfig{})
	a, manual := fakeManualArm()
	s.arm = a
	s.jogEnabled = false
	*manual = true

	res, err := s.DoCommand(ctx, map[string]any{"toggle_jog": true})
	if err != nil || res["jog_enabled"] != true {
		t.Fatalf("toggle_jog in manual mode = (%v, %v), want on", res, err)
	}
	if *manual {
		t.Error("arm still in manual mode after the jog wheels switched on")
	}

	*manual = true // entered again by hand, from the app
	if _, err := s.DoCommand(ctx, map[string]any{"set_jog_enabled": false}); err != nil {
		t.Fatalf("set_jog_enabled false: %v", err)
	}
	if !*manual {
		t.Error("switching the jog wheels off left manual mode")
	}
}

func TestJogOnStaysOffWhenManualModeFails(t *testing.T) {
	for name, a := range map[string]*inject.Arm{
		"cannot read": {ManualModeFunc: func(context.Context, map[string]any) (bool, error) {
			return false, errors.New("arm unreachable")
		}},
		"refuses to leave": {
			ManualModeFunc: func(context.Context, map[string]any) (bool, error) { return true, nil },
			SetManualModeFunc: func(context.Context, bool, time.Duration, map[string]any) error {
				return errors.New("controller busy")
			},
		},
	} {
		t.Run(name, func(t *testing.T) {
			s := newTestService(t, &DialControlMotionConfig{})
			s.arm = a
			s.jogEnabled = false
			if _, err := s.DoCommand(context.Background(), map[string]any{"toggle_jog": true}); err == nil {
				t.Error("toggle_jog: expected error, got nil")
			}
			if s.jogEnabled {
				t.Error("jog wheels on although manual mode could not be left")
			}
		})
	}
}

// TestJogOnWithoutManualModeSupport checks that an arm answering ManualMode
// with an unimplemented error, as the fake and sim arms and arm modules
// without manual mode do, still lets the jog wheels switch on.
func TestJogOnWithoutManualModeSupport(t *testing.T) {
	for name, unimplemented := range map[string]error{
		"grpc status": rdkgrpc.UnimplementedError,
		"plain error": errors.New("manual mode unimplemented"),
	} {
		t.Run(name, func(t *testing.T) {
			s := newTestService(t, &DialControlMotionConfig{})
			s.arm = &inject.Arm{ManualModeFunc: func(context.Context, map[string]any) (bool, error) {
				return false, unimplemented
			}}
			s.jogEnabled = false
			res, err := s.DoCommand(context.Background(), map[string]any{"toggle_jog": true})
			if err != nil || res["jog_enabled"] != true {
				t.Errorf("toggle_jog = (%v, %v), want on", res, err)
			}
		})
	}
}
