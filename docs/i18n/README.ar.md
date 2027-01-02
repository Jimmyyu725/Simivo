<div align="center">

# Simivo Engine

**محرك محاكاة بلغة Rust بخطوات زمنية ثابتة، من إجلاء الحشود إلى مدارات الكواكب.**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · [繁體中文](README.zh-Hant.md) · [日本語](README.ja.md) · [한국어](README.ko.md) · [Español](README.es.md) · [Français](README.fr.md) · [Deutsch](README.de.md) · [Português (Brasil)](README.pt-BR.md) · [Русский](README.ru.md) · [Italiano](README.it.md) · **العربية**

</div>

[البنية](../../docs/ARCHITECTURE.md) · [واجهة البرمجة الأصلية](../../docs/NATIVE.md) · [بيئة محاكاة الكواكب](../../docs/ADAPTER.md) · [اختبارات قابلية التوسع](../../docs/SCALE.md) · [المشاهد وإعادة التشغيل](../../docs/SCENES.md) · [تقدّم المشروع (بالصينية)](../../simivo-progress.md)

يدير تطبيقك حالة العالم وقواعده. مرّر إلى Simivo الزمن المنقضي أو عددًا محددًا من الخطوات. يعمل المنطق نفسه في الاختبارات وإعادة التشغيل والنوافذ التفاعلية بصرف النظر عن معدل تحديث الشاشة.

تحاكي [المشاهد التجريبية (`simivo-scenes`)](../../docs/SCENES.md) حركة المرور والمعارك وبيئة لاختبار الأوامر وعمليات الإجلاء بخطوات مدتها 20 ملّي ثانية. يعرضها [Playground على Mac](../../crates/playground/README.md) وفق معدل تحديث الشاشة. لا تتطلب `simivo` أيًّا من هاتين الحزمتين.

## البدء السريع

باستخدام Rust 1.101 أو أحدث، جرّب إجلاء حشد أو دفع عوائق بأجسام صلبة أو حساب انتقال مداري دون فتح نافذة.

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked -p simivo-navigation --example evacuation
cargo run --locked -p simivo-physics --example rescue_push
cargo run --locked --no-default-features --example native
```

[`stealth_patrol`](../../crates/ai/examples/stealth_patrol.rs) · [`evacuation_feedback`](../../crates/media/examples/evacuation_feedback.rs) · [`headless`](../../crates/bevy/examples/headless.rs) · [`flyby`](../../crates/bevy/examples/flyby.rs)

## وحدات المحرك

[`navigation`](../../docs/NAVIGATION_API.md) · [`physics`](../../crates/physics/README.md) · [`ai`](../../crates/ai/README.md) · [`scene + save`](../../docs/SCENE_SAVE_API.md) · [`media`](../../crates/media/README.md)

| الحزمة | الوظيفة |
| --- | --- |
| [simivo](../../src/lib.rs) | نقطة الدخول الموحّدة التي تعيد تصدير الوحدات عبر أعلام الميزات |
| [simivo-core](../../crates/core/src/lib.rs) | خطوات ثابتة وتنفيذ الوحدات بالترتيب وتحديد عدد خطوات التعويض والتقدّم اليدوي |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | البحث ضمن نصف قطر بإحداثيات صحيحة وتوجيه المسارات إلى وجهة مشتركة |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | محاكاة المرور بخطوات ثابتة على طرق دائرية أحادية المسار |
| [simivo-navigation](../../crates/navigation/src/lib.rs) | البحث عن المسارات على شبكة وحقول التدفق وتفادي العوائق في الحشود |
| [simivo-physics](../../crates/physics/src/lib.rs) | استعلامات التصادم ثنائية الأبعاد وديناميكيات الأجسام الصلبة ولقطات الحالة |
| [simivo-ai](../../crates/ai/src/lib.rs) | الإدراك والذاكرة وآلات الحالات وأشجار السلوك |
| [simivo-scene](../../crates/scene/src/lib.rs) | الانتقال بين المشاهد وربط المعرّفات بأجيالها |
| [simivo-save](../../crates/save/src/lib.rs) | حفظ اللعب الفردي وتحميله وترحيل الإصدارات وإعادة تعيين معرّفات الكيانات |
| [simivo-media](../../crates/media/src/lib.rs) | تحميل الموارد ومزج الرسوم المتحركة وخلط الصوت برمجيًا |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | مدارات الجسمين، انتقالات لامبرت، حساب الالتقاء ودخول نطاق الجاذبية، ومحاور الدفع |
| [simivo-camera](../../crates/camera/src/lib.rs) | الإحداثيات النسبية للكاميرا، الإسقاط المنظوري، اقتصاص مجال الرؤية والالتقاط |
| [simivo-planet](../../crates/planet/src/lib.rs) | مستويات تفصيل رباعية الشجرة للكرة المكعبة، بث الشبكات غير المتزامن، وعينات سطح `Relief` |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | نظام Bevy ECS وتضاريس الكواكب ولقطات المشاهد وأدوات تحميل الوسائط |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | جهاز `wgpu` دون واجهة، قراءة بكسلات RGBA8، وقياس أزمنة مراحل GPU القابل للإيقاف المؤقت |

## التثبيت

استخدم Git بدلًا من crates.io. تستخدم الميزة الافتراضية `bevy` [نسخة Bevy المضمّنة](../../BEVY.md). تظل كل وحدات المحاكاة متاحة دون Bevy أو `wgpu` عند تعطيل الميزات الافتراضية. اختر سطرًا واحدًا من أسطر التبعيات التالية:

```toml
[dependencies]
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# المحاكاة فقط (دون Bevy أو wgpu):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# تكامل التصيير الكامل (مخطط تصيير Bevy + أدوات GPU دون واجهة):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| الميزة | افتراضيًا | تفعّل |
| --- | --- | --- |
| `bevy` | نعم | `simivo::runtime::PlanetRuntime` + `simivo::bevy` (`PlanetLodPlugin`, `SimivoScenePlugin`, `SimivoMediaPlugin` وإعادة تصدير بيئة تشغيل Bevy المضمّنة) |
| `gpu` | لا | `simivo::gpu` (قراءة `wgpu` دون واجهة وساعة توقيت GPU `Clock`) |
| `render` | لا | `bevy` + `gpu` + [محوّل مخطط التصيير](../../crates/bevy/src/graph.rs) (`RenderHost`) و[أدوات الجهاز المشترك](../../crates/bevy/src/gpu.rs) |

> إذا كان تطبيقك يعتمد مباشرة على `bevy` أيضًا، فاجعل كلًا من `simivo` و`bevy` يشيران إلى هذا المستودع نفسه (وبنفس قيمة `rev`). راجع [دليل Bevy المضمّن (بالإنجليزية)](../../BEVY.md) لإعداد المضيف وتكامل الإضافة وإشعارات الأطراف الثالثة.

عند تمرير 25 ملّي ثانية، ينفّذ المجدول خطوتين مدة كل منهما 10 ملّي ثوانٍ ويحتفظ بخمس ملّي ثوانٍ للتحديث التالي.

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

## التحقق

```sh
python3 tools/check_docs.py
python3 tools/round.py check simivo --no-default-features
```

لتشغيل جميع الاختبارات وبناء نسخة الإصدار، استخدم جهازًا مزودًا بمعالج رسومات وPython 3.11 أو أحدث. نفّذ `cargo fetch --locked` ثم `python3 tools/round.py final`.

توثَّق اختبارات بطاقة الرسوميات (`readback` و`device` و`graph`) والتحقق من Bevy المضمّن في [BEVY.md (بالإنجليزية)](../../BEVY.md#updating-and-verification).

## الترخيص والمصدر

نشأ Simivo من [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp). تضم مساحة العمل المستقلة هذه المكتبات والتطبيقات التجريبية واختبارات الأداء والاختبارات الوظيفية.

مرخّص بترخيص مزدوج تحت [MIT](../../LICENSE-MIT) أو [Apache-2.0](../../LICENSE-APACHE) وفق اختيارك. وتخضع شيفرة Bevy المضمّنة ومكونات الأطراف الثالثة [لتراخيصها الخاصة (بالإنجليزية)](../../BEVY.md#licenses-and-attributions).
