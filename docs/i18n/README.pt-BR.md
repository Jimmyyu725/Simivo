<div align="center">

# Simivo Engine

**Simulação com passo fixo, mecânica orbital e terrenos planetários em Rust. Bevy é opcional.**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · [繁體中文](README.zh-Hant.md) · [日本語](README.ja.md) · [한국어](README.ko.md) · [Español](README.es.md) · [Français](README.fr.md) · [Deutsch](README.de.md) · **Português (Brasil)** · [Русский](README.ru.md) · [Italiano](README.it.md) · [العربية](README.ar.md)

</div>

[Arquitetura](../../docs/ARCHITECTURE.md) · [API nativa](../../docs/NATIVE.md) · [Simulação planetária](../../docs/ADAPTER.md) · [Testes de escala](../../docs/SCALE.md) (EN)

---

## Visão geral

Simivo é uma biblioteca modular em Rust para mecânica orbital em dupla precisão (`f64`), projeção relativa à câmera em mundos de grande escala e streaming de terreno planetário em esfera cúbica, com uma camada opcional de integração ao Bevy.

- **Precisão em escala planetária** — órbitas são propagadas em `f64` (unidades do SI) e recentralizadas em uma origem local antes da conversão para `f32`, evitando tremor na renderização.
- **Independente ou integrado ao Bevy** — execute os crates de simulação sem janela nem GPU, ou conecte diretamente ao ECS e sistema de assets do Bevy.
- **Repositório autocontido** — Bevy 0.20.0-dev e `bevy_mikktspace` vêm incorporados em `vendor/bevy` (sem submódulos Git nem forks externos). Os exemplos usam apenas matemática procedural.

| Crate | Finalidade |
| --- | --- |
| [simivo](../../src/lib.rs) | Crate de entrada unificado que reexporta os módulos por feature flags |
| [simivo-core](../../crates/core/src/lib.rs) | Passos fixos, execução ordenada dos módulos, limite de passos de recuperação e avanço manual |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | Consultas por raio em coordenadas inteiras e rotas para um destino comum |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | Tráfego com passo fixo em circuitos de faixa única |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | Órbitas de dois corpos, transferências de Lambert, encontros e entrada em SOI, eixos de queima |
| [simivo-camera](../../crates/camera/src/lib.rs) | Coordenadas relativas à câmera, projeção, recorte de frustum e picking |
| [simivo-planet](../../crates/planet/src/lib.rs) | LOD quadtree em esfera cúbica, streaming assíncrono de malhas e amostragem de superfície `Relief` |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | Integração ECS/assets do Bevy (`PlanetLodPlugin`), grafo de render (`RenderHost`) e utilitários GPU compartilhados |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | Dispositivo `wgpu` headless, leitura de pixels RGBA8 e medição pausável de passos na GPU |

## Instalação

Requer **Rust 1.101.0+** e as [dependências de plataforma do Bevy](https://bevy.org/learn/quick-start/getting-started/setup/) ao usar as features `bevy` ou `render`. Os crates do Simivo definem `publish = false` e são instalados via Git.

### Adicionar ao `Cargo.toml`

```toml
[dependencies]
# Padrão: core, orbit, camera, planet + integração embutida ao Bevy (feature `bevy`)
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# Somente simulação (sem Bevy nem wgpu):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# Integração completa de renderização (grafo de render Bevy + utilitários GPU headless):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| Feature | Padrão | Habilita |
| --- | --- | --- |
| `bevy` | Sim | `simivo::runtime::PlanetRuntime` + `simivo::bevy` (`PlanetLodPlugin` + reexportações do runtime embutido do Bevy) |
| `gpu` | Não | `simivo::gpu` (leitura `wgpu` headless e `Clock` de tempos de GPU) |
| `render` | Não | `bevy` + `gpu` + [adaptador de grafo de render](../../crates/bevy/src/graph.rs) (`RenderHost`) e [utilitários de dispositivo compartilhado](../../crates/bevy/src/gpu.rs) |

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

> Se sua aplicação também depender diretamente de `bevy`, aponte tanto `simivo` quanto `bevy` para este mesmo repositório (com o mesmo `rev`). Veja o [Guia do Bevy embutido (em inglês)](../../BEVY.md) para configuração de host, integração do plugin e avisos de terceiros.

### Início rápido

Experimente três exemplos sem janela: transferência orbital sem Bevy, descida até a superfície com `PlanetRuntime` e sobrevoo usando o plugin diretamente.

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked --no-default-features --example native
cargo run --locked -p simivo-bevy --example headless
cargo run --locked -p simivo-bevy --example flyby
```

Outros exemplos: [`embedded`](../../examples/embedded.rs) (`cargo run --locked --example embedded`) e [`speed`](../../crates/orbit/examples/speed.rs) (`cargo run --locked --release -p simivo-orbit --example speed`).

Para executar verificações e testes do workspace:

```sh
python3 tools/check_docs.py
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets --all-features --no-deps -- -D warnings
cargo test --locked --workspace --all-targets --all-features
cargo test --locked --workspace --all-features --doc
```

Testes com GPU (`readback`, `device`, `graph`) e verificação do Bevy embutido estão descritos em [BEVY.md (em inglês)](../../BEVY.md#updating-and-verification).

## Licença e origem

Originado do projeto de código aberto [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp) e mantido como um workspace independente de engine (apenas engine, exemplos e testes — sem jogos nem assets).

Licenciamento duplo sob [MIT](../../LICENSE-MIT) ou [Apache-2.0](../../LICENSE-APACHE), à sua escolha. O Bevy embutido e os componentes de terceiros seguem suas [respectivas licenças (em inglês)](../../BEVY.md#licenses-and-attributions).
