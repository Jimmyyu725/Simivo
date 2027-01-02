<div align="center">

# Simivo Engine

**Motor de simulação em Rust com passos de tempo fixos, de evacuações a órbitas planetárias.**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · [繁體中文](README.zh-Hant.md) · [日本語](README.ja.md) · [한국어](README.ko.md) · [Español](README.es.md) · [Français](README.fr.md) · [Deutsch](README.de.md) · **Português (Brasil)** · [Русский](README.ru.md) · [Italiano](README.it.md) · [العربية](README.ar.md)

</div>

[Arquitetura](../../docs/ARCHITECTURE.md) · [API nativa](../../docs/NATIVE.md) · [Simulação planetária](../../docs/ADAPTER.md) · [Testes de escala](../../docs/SCALE.md) · [Cenas e replays](../../docs/SCENES.md) · [Progresso (chinês)](../../simivo-progress.md)

Seu aplicativo gerencia o mundo e as regras. Informe ao Simivo o tempo decorrido ou o número exato de passos. A mesma lógica funciona em testes, replays e janelas interativas, independentemente da taxa de atualização da tela.

As [cenas de exemplo (`simivo-scenes`)](../../docs/SCENES.md) simulam trânsito urbano, batalhas, um ambiente de comandos e evacuações em passos de 20 ms. O [Playground para Mac](../../crates/playground/README.md) desenha as cenas no ritmo da tela. O `simivo` não exige nenhum desses dois pacotes.

## Início rápido

Com Rust 1.101 ou posterior, experimente sem abrir janelas: evacue uma multidão, empurre obstáculos com corpos rígidos ou calcule uma transferência orbital.

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked -p simivo-navigation --example evacuation
cargo run --locked -p simivo-physics --example rescue_push
cargo run --locked --no-default-features --example native
```

[`stealth_patrol`](../../crates/ai/examples/stealth_patrol.rs) · [`evacuation_feedback`](../../crates/media/examples/evacuation_feedback.rs) · [`headless`](../../crates/bevy/examples/headless.rs) · [`flyby`](../../crates/bevy/examples/flyby.rs)

## Módulos do motor

[`navigation`](../../docs/NAVIGATION_API.md) · [`physics`](../../crates/physics/README.md) · [`ai`](../../crates/ai/README.md) · [`scene + save`](../../docs/SCENE_SAVE_API.md) · [`media`](../../crates/media/README.md)

| Crate | Finalidade |
| --- | --- |
| [simivo](../../src/lib.rs) | Crate de entrada unificado que reexporta os módulos por feature flags |
| [simivo-core](../../crates/core/src/lib.rs) | Passos fixos, execução ordenada dos módulos, limite de passos de recuperação e avanço manual |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | Consultas por raio em coordenadas inteiras e rotas para um destino comum |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | Tráfego com passo fixo em circuitos de faixa única |
| [simivo-navigation](../../crates/navigation/src/lib.rs) | Busca de caminhos em grade, campos de fluxo e desvio de obstáculos em grupo |
| [simivo-physics](../../crates/physics/src/lib.rs) | Consultas de colisão 2D, corpos rígidos e capturas de estado |
| [simivo-ai](../../crates/ai/src/lib.rs) | Percepção, memória, máquinas de estados e árvores de comportamento |
| [simivo-scene](../../crates/scene/src/lib.rs) | Transições de cena e identificadores por geração |
| [simivo-save](../../crates/save/src/lib.rs) | Salvar e carregar partidas individuais, migrar versões e remapear entidades |
| [simivo-media](../../crates/media/src/lib.rs) | Carregamento de recursos, combinação de animações e mixagem de áudio por software |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | Órbitas de dois corpos, transferências de Lambert, encontros e entrada em SOI, eixos de queima |
| [simivo-camera](../../crates/camera/src/lib.rs) | Coordenadas relativas à câmera, projeção, recorte de frustum e picking |
| [simivo-planet](../../crates/planet/src/lib.rs) | LOD quadtree em esfera cúbica, streaming assíncrono de malhas e amostragem de superfície `Relief` |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | Bevy ECS, terreno planetário, capturas de cena e carregadores de mídia |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | Dispositivo `wgpu` headless, leitura de pixels RGBA8 e medição pausável de passos na GPU |

## Instalação

Use o Git em vez do crates.io. A funcionalidade padrão `bevy` usa a [cópia integrada do Bevy](../../BEVY.md). Se desativar as funcionalidades padrão, todos os módulos de simulação continuarão disponíveis sem Bevy nem `wgpu`. Escolha uma única linha de dependência:

```toml
[dependencies]
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# Somente simulação (sem Bevy nem wgpu):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# Integração completa de renderização (grafo de render Bevy + utilitários GPU headless):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| Feature | Padrão | Habilita |
| --- | --- | --- |
| `bevy` | Sim | `simivo::runtime::PlanetRuntime` + `simivo::bevy` (`PlanetLodPlugin`, `SimivoScenePlugin`, `SimivoMediaPlugin` + reexportações do runtime embutido do Bevy) |
| `gpu` | Não | `simivo::gpu` (leitura `wgpu` headless e `Clock` de tempos de GPU) |
| `render` | Não | `bevy` + `gpu` + [adaptador de grafo de render](../../crates/bevy/src/graph.rs) (`RenderHost`) e [utilitários de dispositivo compartilhado](../../crates/bevy/src/gpu.rs) |

> Se sua aplicação também depender diretamente de `bevy`, aponte tanto `simivo` quanto `bevy` para este mesmo repositório (com o mesmo `rev`). Veja o [Guia do Bevy embutido (em inglês)](../../BEVY.md) para configuração de host, integração do plugin e avisos de terceiros.

Ao receber 25 ms, o agendador executa dois passos de 10 ms e reserva 5 ms para a próxima atualização.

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

## Verificação

```sh
python3 tools/check_docs.py
python3 tools/round.py check simivo --no-default-features
```

Para executar todos os testes e compilar em modo release, use uma máquina com GPU e Python 3.11 ou posterior. Execute `cargo fetch --locked` e depois `python3 tools/round.py final`.

Testes com GPU (`readback`, `device`, `graph`) e verificação do Bevy embutido estão descritos em [BEVY.md (em inglês)](../../BEVY.md#updating-and-verification).

## Licença e origem

O Simivo surgiu do [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp). Este espaço de trabalho independente inclui bibliotecas, aplicativos de exemplo, benchmarks e testes.

Licenciamento duplo sob [MIT](../../LICENSE-MIT) ou [Apache-2.0](../../LICENSE-APACHE), à sua escolha. O Bevy embutido e os componentes de terceiros seguem suas [respectivas licenças (em inglês)](../../BEVY.md#licenses-and-attributions).
