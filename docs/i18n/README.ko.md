<div align="center">

# Simivo Engine

**Rust 기반 고정 시간 간격 시뮬레이션, 궤도 역학, 행성 지형 스트리밍. Bevy 연동은 선택 사항입니다.**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · [繁體中文](README.zh-Hant.md) · [日本語](README.ja.md) · **한국어** · [Español](README.es.md) · [Français](README.fr.md) · [Deutsch](README.de.md) · [Português (Brasil)](README.pt-BR.md) · [Русский](README.ru.md) · [Italiano](README.it.md) · [العربية](README.ar.md)

</div>

[모듈 구조](../../docs/ARCHITECTURE.md) · [네이티브 API](../../docs/NATIVE.md) · [행성 런타임](../../docs/ADAPTER.md) · [규모별 벤치마크](../../docs/SCALE.md) (EN)

---

## 소개

Simivo는 배정밀도(`f64`) 궤도 역학, 카메라 상대 대규모 월드 투영, 큐브드 스피어 행성 지형 스트리밍을 제공하는 모듈형 Rust 라이브러리이며, 선택적 Bevy 통합 레이어를 포함합니다.

- **행성 규모 정밀도** — 궤도는 `f64`(SI 단위)로 전파하고 렌더링 직전에 로컬 원점 기준으로 재조정해 `f32`로 변환하므로 대규모 월드 떨림을 방지합니다.
- **단독 실행 또는 Bevy 통합** — 핵심 시뮬레이션 크레이트는 창이나 GPU 없이 동작하며 Bevy ECS 및 에셋 시스템에도 바로 연결할 수 있습니다.
- **자체 포함 저장소** — Bevy 0.20.0-dev와 `bevy_mikktspace`가 `vendor/bevy`에 내장되어 있어 Git 서브모듈이나 외부 Bevy 포크가 필요 없으며, 모든 예제는 순수 수학 데이터를 사용합니다.

| 크레이트 | 역할 |
| --- | --- |
| [simivo](../../src/lib.rs) | 피처 플래그로 아래 모듈을 재내보내는 통합 진입 크레이트 |
| [simivo-core](../../crates/core/src/lib.rs) | 고정 시간 간격, 등록 순서에 따른 모듈 실행, 지연 보정 횟수 제한 및 수동 진행 |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | 정수 좌표 반경 검색 및 공통 목적지 경로 탐색 |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | 단일 차선 순환 도로의 고정 시간 간격 교통 시뮬레이션 |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | 이체 궤도, Lambert 전이, 조우 및 중력권 진입 솔버, 분사 좌표축 |
| [simivo-camera](../../crates/camera/src/lib.rs) | 카메라 상대 좌표, 원근 투영, 절두체 클리핑, 화면 피킹 |
| [simivo-planet](../../crates/planet/src/lib.rs) | 큐브드 스피어 쿼드트리 LOD, 비동기 메시 스트리밍, `Relief` 지표 샘플링 |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | Bevy ECS/에셋 통합(`PlanetLodPlugin`), 렌더 그래프(`RenderHost`), 공유 GPU 헬퍼 |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | 헤드리스 `wgpu` 디바이스, RGBA8 픽셀 리드백, 일시 정지 가능한 GPU 패스 타이밍 |

## 설치

**Rust 1.101.0+** 가 필요하며, `bevy` 또는 `render` 피처를 사용할 경우 [Bevy 플랫폼 종속성](https://bevy.org/learn/quick-start/getting-started/setup/)이 필요합니다. Simivo 크레이트는 `publish = false`로 설정되어 있으며 Git으로 설치합니다.

### `Cargo.toml`에 추가

```toml
[dependencies]
# 기본: core, orbit, camera, planet + 내장 Bevy 통합 (`bevy` 피처)
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# 시뮬레이션 전용 (Bevy 및 wgpu 제외):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# 전체 렌더링 통합 (Bevy 렌더 그래프 + 헤드리스 GPU 헬퍼):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| 피처 | 기본값 | 활성화 항목 |
| --- | --- | --- |
| `bevy` | 켜짐 | `simivo::runtime::PlanetRuntime` + `simivo::bevy` (`PlanetLodPlugin` 및 내장 Bevy 런타임 재내보내기) |
| `gpu` | 꺼짐 | `simivo::gpu` (헤드리스 `wgpu` 리드백 및 GPU 패스 `Clock`) |
| `render` | 꺼짐 | `bevy` + `gpu` + [렌더 그래프 어댑터](../../crates/bevy/src/graph.rs)(`RenderHost`) 및 [공유 디바이스 헬퍼](../../crates/bevy/src/gpu.rs) |

```rust
use simivo::prelude::{Schedule, Tick};
use std::time::Duration;

fn main() {
    let mut distance = 0;
    let mut sim = Schedule::new(Duration::from_millis(10), 4).unwrap();
    sim.add_module(|d: &mut i32, _: Tick| *d += 3);
    let frame = sim.advance(&mut distance, Duration::from_millis(25)).unwrap();
    assert_eq!((distance, frame.ticks, frame.remainder.as_millis()), (6, 2, 5));
}
```

> 앱이 `bevy`에도 직접 의존한다면 `simivo`와 `bevy` 모두 이 저장소(동일한 `rev`)를 가리켜야 합니다. 호스트 설정, 플러그인 통합 및 서드파티 고지는 [내장 Bevy 가이드(영어)](../../BEVY.md)를 참고하세요.

### 빠른 시작

창을 열지 않는 세 예제입니다. Bevy 없이 궤도 전이를 계산하고, `PlanetRuntime`으로 지표면까지 하강한 뒤, 플러그인으로 행성 근접 비행을 시뮬레이션합니다.

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked --no-default-features --example native
cargo run --locked -p simivo-bevy --example headless
cargo run --locked -p simivo-bevy --example flyby
```

추가 예제: [`embedded`](../../examples/embedded.rs)(`cargo run --locked --example embedded`), [`speed`](../../crates/orbit/examples/speed.rs)(`cargo run --locked --release -p simivo-orbit --example speed`).

워크스페이스 검사 및 테스트 실행:

```sh
python3 tools/check_docs.py
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets --all-features --no-deps -- -D warnings
cargo test --locked --workspace --all-targets --all-features
cargo test --locked --workspace --all-features --doc
```

GPU 테스트(`readback`, `device`, `graph`) 및 내장 Bevy 검증 방법은 [BEVY.md(영어)](../../BEVY.md#updating-and-verification)에 정리되어 있습니다.

## 라이선스 및 출처

오픈소스 [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp)에서 파생되어 독립 엔진 워크스페이스로 유지 관리됩니다(엔진, 예제, 테스트만 포함하며 게임 및 에셋은 포함되지 않음).

[MIT](../../LICENSE-MIT) 또는 [Apache-2.0](../../LICENSE-APACHE) 듀얼 라이선스 중 선택할 수 있습니다. 내장 Bevy 및 서드파티 컴포넌트는 [각 라이선스(영어)](../../BEVY.md#licenses-and-attributions)를 따릅니다.
