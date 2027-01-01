<div align="center">

# Simivo Engine

**محاكاة بخطوات زمنية ثابتة وميكانيكا المدارات وتضاريس الكواكب بلغة Rust، مع دعم اختياري لـ Bevy.**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · [繁體中文](README.zh-Hant.md) · [日本語](README.ja.md) · [한국어](README.ko.md) · [Español](README.es.md) · [Français](README.fr.md) · [Deutsch](README.de.md) · [Português (Brasil)](README.pt-BR.md) · [Русский](README.ru.md) · [Italiano](README.it.md) · **العربية**

</div>

[البنية](../../docs/ARCHITECTURE.md) · [واجهة البرمجة الأصلية](../../docs/NATIVE.md) · [بيئة محاكاة الكواكب](../../docs/ADAPTER.md) · [اختبارات قابلية التوسع](../../docs/SCALE.md) (EN)

---

## نظرة عامة

Simivo مكتبة معيارية بلغة Rust لميكانيكا المدارات بدقة مزدوجة (`f64`)، والإسقاط النسبي للكاميرا في العوالم الضخمة، وبث تضاريس الكواكب عبر الكرة المكعبة، مع طبقة تكامل اختيارية لمحرك Bevy.

- **دقة على مستوى الكواكب** — تُحسب المدارات بدقة `f64` (وحدات النظام الدولي SI) ثم يُطرح أصل محلي قبل التحويل إلى `f32` لتفادي اهتزاز التصيير.
- **مستقلة أو مدمجة مع Bevy** — شغّل حزم المحاكاة الأساسية دون نافذة أو بطاقة رسوميات، أو اربطها مباشرة مع نظام ECS والأصول في Bevy.
- **مستودع مكتفٍ ذاتيًا** — شيفرة Bevy 0.20.0-dev و`bevy_mikktspace` مضمّنة مباشرة في `vendor/bevy` دون وحدات Git فرعية أو تفريعات خارجية، وتعتمد جميع الأمثلة على رياضيات إجرائية فقط.

| الحزمة | الوظيفة |
| --- | --- |
| [simivo](../../src/lib.rs) | نقطة الدخول الموحّدة التي تعيد تصدير الوحدات عبر أعلام الميزات |
| [simivo-core](../../crates/core/src/lib.rs) | خطوات ثابتة وتنفيذ الوحدات بالترتيب وتحديد عدد خطوات التعويض والتقدّم اليدوي |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | البحث ضمن نصف قطر بإحداثيات صحيحة وتوجيه المسارات إلى وجهة مشتركة |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | محاكاة المرور بخطوات ثابتة على طرق دائرية أحادية المسار |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | مدارات الجسمين، انتقالات لامبرت، حساب الالتقاء ودخول نطاق الجاذبية، ومحاور الدفع |
| [simivo-camera](../../crates/camera/src/lib.rs) | الإحداثيات النسبية للكاميرا، الإسقاط المنظوري، اقتصاص مجال الرؤية والالتقاط |
| [simivo-planet](../../crates/planet/src/lib.rs) | مستويات تفصيل رباعية الشجرة للكرة المكعبة، بث الشبكات غير المتزامن، وعينات سطح `Relief` |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | تكامل Bevy ECS والأصول (`PlanetLodPlugin`)، ومخطط التصيير (`RenderHost`) وأدوات GPU المشتركة |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | جهاز `wgpu` دون واجهة، قراءة بكسلات RGBA8، وقياس أزمنة مراحل GPU القابل للإيقاف المؤقت |

## التثبيت

يتطلب **Rust 1.101.0+** و[اعتماديات النظام لمحرك Bevy](https://bevy.org/learn/quick-start/getting-started/setup/) عند تفعيل الميزتين `bevy` أو `render`. جميع حزم Simivo مضبوطة على `publish = false` وتُثبّت عبر Git.

### الإضافة إلى `Cargo.toml`

```toml
[dependencies]
# الافتراضي: core وorbit وcamera وplanet + تكامل Bevy المضمّن (ميزة `bevy`)
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# المحاكاة فقط (دون Bevy أو wgpu):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# تكامل التصيير الكامل (مخطط تصيير Bevy + أدوات GPU دون واجهة):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| الميزة | افتراضيًا | تفعّل |
| --- | --- | --- |
| `bevy` | نعم | `simivo::runtime::PlanetRuntime` + `simivo::bevy` (`PlanetLodPlugin` وإعادة تصدير بيئة تشغيل Bevy المضمّنة) |
| `gpu` | لا | `simivo::gpu` (قراءة `wgpu` دون واجهة وساعة توقيت GPU `Clock`) |
| `render` | لا | `bevy` + `gpu` + [محوّل مخطط التصيير](../../crates/bevy/src/graph.rs) (`RenderHost`) و[أدوات الجهاز المشترك](../../crates/bevy/src/gpu.rs) |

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

> إذا كان تطبيقك يعتمد مباشرة على `bevy` أيضًا، فاجعل كلًا من `simivo` و`bevy` يشيران إلى هذا المستودع نفسه (وبنفس قيمة `rev`). راجع [دليل Bevy المضمّن (بالإنجليزية)](../../BEVY.md) لإعداد المضيف وتكامل الإضافة وإشعارات الأطراف الثالثة.

### البدء السريع

جرّب ثلاثة أمثلة من دون نوافذ: انتقال مداري من دون Bevy، وهبوط نحو السطح باستخدام `PlanetRuntime`، وتحليق قرب كوكب باستخدام الإضافة مباشرةً.

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked --no-default-features --example native
cargo run --locked -p simivo-bevy --example headless
cargo run --locked -p simivo-bevy --example flyby
```

أمثلة أخرى: [`embedded`](../../examples/embedded.rs) (`cargo run --locked --example embedded`) و[`speed`](../../crates/orbit/examples/speed.rs) (`cargo run --locked --release -p simivo-orbit --example speed`).

لتشغيل فحوصات واختبارات مساحة العمل:

```sh
python3 tools/check_docs.py
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets --all-features --no-deps -- -D warnings
cargo test --locked --workspace --all-targets --all-features
cargo test --locked --workspace --all-features --doc
```

توثَّق اختبارات بطاقة الرسوميات (`readback` و`device` و`graph`) والتحقق من Bevy المضمّن في [BEVY.md (بالإنجليزية)](../../BEVY.md#updating-and-verification).

## الترخيص والمصدر

نشأ Simivo من مشروع [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp) مفتوح المصدر ويُصان حاليًا كمساحة عمل مستقلة للمحرك فقط (المحرك والأمثلة والاختبارات، دون أي ألعاب أو أصول ألعاب).

مرخّص بترخيص مزدوج تحت [MIT](../../LICENSE-MIT) أو [Apache-2.0](../../LICENSE-APACHE) وفق اختيارك. وتخضع شيفرة Bevy المضمّنة ومكونات الأطراف الثالثة [لتراخيصها الخاصة (بالإنجليزية)](../../BEVY.md#licenses-and-attributions).
