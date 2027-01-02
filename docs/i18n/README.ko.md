<div align="center">

# Simivo Engine

**군중 대피부터 행성 궤도까지, 고정 시간 간격으로 시뮬레이션하는 Rust 엔진.**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · [繁體中文](README.zh-Hant.md) · [日本語](README.ja.md) · **한국어** · [Español](README.es.md) · [Français](README.fr.md) · [Deutsch](README.de.md) · [Português (Brasil)](README.pt-BR.md) · [Русский](README.ru.md) · [Italiano](README.it.md) · [العربية](README.ar.md)

</div>

[모듈 구조](../../docs/ARCHITECTURE.md) · [네이티브 API](../../docs/NATIVE.md) · [행성 런타임](../../docs/ADAPTER.md) · [규모별 벤치마크](../../docs/SCALE.md) · [장면 및 리플레이](../../docs/SCENES.md) · [개발 현황(중국어)](../../simivo-progress.md)

애플리케이션이 월드 상태와 규칙을 관리하고 Simivo에 경과 시간이나 실행할 스텝 수를 전달합니다. 화면 주사율과 무관하게 테스트, 리플레이, 대화형 앱에서 같은 로직을 쓸 수 있습니다.

[예제 장면 (`simivo-scenes`)](../../docs/SCENES.md)은 도시 교통, 전투, 명령 샌드박스, 대피 구조를 20밀리초씩 진행합니다. [Mac Playground](../../crates/playground/README.md)는 화면 주사율에 맞춰 그립니다. `simivo`를 사용할 때 두 패키지는 필수가 아닙니다.

## 빠른 시작

Rust 1.101 이상에서 창을 열지 않고 군중 대피, 강체로 장애물 밀기, 궤도 전이를 실행해 보세요.

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked -p simivo-navigation --example evacuation
cargo run --locked -p simivo-physics --example rescue_push
cargo run --locked --no-default-features --example native
```

[`stealth_patrol`](../../crates/ai/examples/stealth_patrol.rs) · [`evacuation_feedback`](../../crates/media/examples/evacuation_feedback.rs) · [`headless`](../../crates/bevy/examples/headless.rs) · [`flyby`](../../crates/bevy/examples/flyby.rs)

## 엔진 모듈

[`navigation`](../../docs/NAVIGATION_API.md) · [`physics`](../../crates/physics/README.md) · [`ai`](../../crates/ai/README.md) · [`scene + save`](../../docs/SCENE_SAVE_API.md) · [`media`](../../crates/media/README.md)

| 크레이트 | 역할 |
| --- | --- |
| [simivo](../../src/lib.rs) | 피처 플래그로 아래 모듈을 재내보내는 통합 진입 크레이트 |
| [simivo-core](../../crates/core/src/lib.rs) | 고정 시간 간격, 등록 순서에 따른 모듈 실행, 지연 보정 횟수 제한 및 수동 진행 |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | 정수 좌표 반경 검색 및 공통 목적지 경로 탐색 |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | 단일 차선 순환 도로의 고정 시간 간격 교통 시뮬레이션 |
| [simivo-navigation](../../crates/navigation/src/lib.rs) | 격자 경로 탐색, 흐름장, 군중 충돌 회피 |
| [simivo-physics](../../crates/physics/src/lib.rs) | 2D 충돌 질의, 강체 역학, 스냅샷 |
| [simivo-ai](../../crates/ai/src/lib.rs) | 지각, 기억, 상태 머신, 행동 트리 |
| [simivo-scene](../../crates/scene/src/lib.rs) | 장면 전환과 세대별 핸들 관리 |
| [simivo-save](../../crates/save/src/lib.rs) | 싱글 플레이 저장 및 불러오기, 버전 이전, 엔티티 재매핑 |
| [simivo-media](../../crates/media/src/lib.rs) | 에셋 로드, 애니메이션 블렌딩, 소프트웨어 오디오 믹싱 |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | 이체 궤도, Lambert 전이, 조우 및 중력권 진입 솔버, 분사 좌표축 |
| [simivo-camera](../../crates/camera/src/lib.rs) | 카메라 상대 좌표, 원근 투영, 절두체 클리핑, 화면 피킹 |
| [simivo-planet](../../crates/planet/src/lib.rs) | 큐브드 스피어 쿼드트리 LOD, 비동기 메시 스트리밍, `Relief` 지표 샘플링 |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | Bevy ECS, 행성 지형, 장면 스냅샷, 미디어 로더 |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | 헤드리스 `wgpu` 디바이스, RGBA8 픽셀 리드백, 일시 정지 가능한 GPU 패스 타이밍 |

## 설치

crates.io 대신 Git에서 가져옵니다. 기본 기능인 `bevy`는 [내장 Bevy](../../BEVY.md)를 사용합니다. 기본 기능을 꺼도 Bevy나 `wgpu` 없이 모든 시뮬레이션 모듈을 사용할 수 있습니다. 아래 의존성 중 한 줄을 선택하세요.

```toml
[dependencies]
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# 시뮬레이션 전용 (Bevy 및 wgpu 제외):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# 전체 렌더링 통합 (Bevy 렌더 그래프 + 헤드리스 GPU 헬퍼):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| 피처 | 기본값 | 활성화 항목 |
| --- | --- | --- |
| `bevy` | 켜짐 | `simivo::runtime::PlanetRuntime` + `simivo::bevy` (`PlanetLodPlugin`, `SimivoScenePlugin`, `SimivoMediaPlugin` 및 내장 Bevy 런타임 재내보내기) |
| `gpu` | 꺼짐 | `simivo::gpu` (헤드리스 `wgpu` 리드백 및 GPU 패스 `Clock`) |
| `render` | 꺼짐 | `bevy` + `gpu` + [렌더 그래프 어댑터](../../crates/bevy/src/graph.rs)(`RenderHost`) 및 [공유 디바이스 헬퍼](../../crates/bevy/src/gpu.rs) |

> 앱이 `bevy`에도 직접 의존한다면 `simivo`와 `bevy` 모두 이 저장소(동일한 `rev`)를 가리켜야 합니다. 호스트 설정, 플러그인 통합 및 서드파티 고지는 [내장 Bevy 가이드(영어)](../../BEVY.md)를 참고하세요.

25밀리초를 전달하면 10밀리초씩 두 번 실행하고 남은 5밀리초는 다음 업데이트로 넘깁니다.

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

## 검증

```sh
python3 tools/check_docs.py
python3 tools/round.py check simivo --no-default-features
```

전체 테스트와 릴리스 빌드에는 GPU와 Python 3.11 이상이 필요합니다. `cargo fetch --locked` 다음에 `python3 tools/round.py final`을 실행하세요.

GPU 테스트(`readback`, `device`, `graph`) 및 내장 Bevy 검증 방법은 [BEVY.md(영어)](../../BEVY.md#updating-and-verification)에 정리되어 있습니다.

## 라이선스 및 출처

Simivo는 [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp)에서 분리되어 독립적으로 관리됩니다. 이 작업 공간은 라이브러리, 예제 앱, 벤치마크 및 테스트를 포함합니다.

[MIT](../../LICENSE-MIT) 또는 [Apache-2.0](../../LICENSE-APACHE) 듀얼 라이선스 중 선택할 수 있습니다. 내장 Bevy 및 서드파티 컴포넌트는 [각 라이선스(영어)](../../BEVY.md#licenses-and-attributions)를 따릅니다.
