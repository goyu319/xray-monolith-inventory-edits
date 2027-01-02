# CLAUDE.md — GAMMA カスタムエンジン & MOD 環境

S.T.A.L.K.E.R. Anomaly + GAMMA 環境の作業メモ（エンジン開発部分）。このファイルには、これまでの作業の経緯と決定事項、次に作業するときの注意点をまとめる。

## 環境

- S.T.A.L.K.E.R. Anomaly + GAMMA（MO2 プロファイルは Squared Away）
- **使う exe**：goyu-v051 では **AnomalyDX12.exe**（旧ブランチでは AnomalyDX11AVX.exe）
  - 以前 AnomalyDX12.exe が Squared Away の assert で落ちたのは、本家の exe に Squared Away 用の改造が入っていなかったため
- PC 環境や自作 MOD のメモは、公開しないためにリポジトリ外の個人用メモ（CLAUDE.local.md）に分けてある。必要ならユーザーに貼ってもらう

## 現行ブランチ：`goyu-v051`（2026-11-06〜）

- **土台**：本家 smoke-0n-the-water の **v0.5.1-dev**（brodrigz DLSS 0.71、DX12 フレーム生成、性能改善、Immersive Bodycam 0.3.1 入り）
- **使う exe**：**AnomalyDX12.exe**（本家の FG は DX12 ブリッジ版の exe でしか動かない）
- **上に重ねたもの**
  1. `Revert` 2件：フレームレート上限 2000（`c71f74961`）、起動画面（`0ad6f845a`）。ユーザーの希望で外した
     - Discord（`5de62e4c7`）は外すと「Quark Engine」名義＋招待ボタンになるので、本家の版（ストックの Anomaly 表示）のまま
  2. Fomok の Squared Away 対応（`1cbced1b7`）と、レベルパック読み込みの版数対応（`fc3e34ff6`）
  3. 武器が真っ黒になる修正（`470591042`）。本家 v0.5.1 にも同じバグが残っていた
  4. フリールックの修正 4 件（`755f2f809` `eaba5d776` `0b2c269a6` `75a7c02ca`）
  5. 本家（demonized）2026.11.9 の #759 だけ cherry-pick（`f5c009e67`）：ロード中に Alt+Tab すると雨などの環境音が消える問題の修正。2026.11.9 全体のマージは描画まわりで 75 ファイル衝突するので見送り
  6. 本家 2026.11.9 から不具合修正を追加で cherry-pick（2026-11-12、Actions 43153700174 でビルド成功）
     - そのまま：#745 #746 #764 #771 #763 #760 #765 #823 #820 #824 #815 #813 #811 #808
     - 手で移植：#818（`Feel_Vision.cpp`、`5783d21f3`）
     - #784 は取り込み済みだった。#827 は武器アタッチメント系の CHUDState メンバーが要るのでビルドが通らず revert（`43c11c96e`）
     - 見送り：武器アタッチメント系（#714 #719 #741 #724 #740 #817）、#739、#762、#742、MOD 用の新機能（#748 #757 #782 #752 #758）、#816
  7. 服を剥いだ NPC でのクラッシュ修正（`be9e5121d`、Actions 43168127093）：`CObject::cNameVisual_set` で古いモデルを消す前に骨格ウォールマークを外す（`CKinematics::RenderWallmark` のダングリングポインタ）
  8. `hud_fov` の上限を 1.0 → 1.5（`7fd0027c6`、Actions 43189670747）。GOYU All-in-One のマガジン装填アニメ用 FOV スライダー（0.10〜1.50）のため
  9. 本家 **v0.6-dev**（`d22882ed5`）をマージ（2026-11-13）：DLSS/FSR 0.72、PiP スコープ中の FG（`r_frame_generation_pip`）とレンズのモーションベクター、VRAM 警告で FG が落ちない、AI の経路修正、物理クラッシュ対策、テクスチャ常駐の改善、#825・#827（作り直し版）ほか。衝突は起動画面の画像だけで、GOYU 側を残した。武器が真っ黒になる修正は本家 v0.6 にもまだ無いので引き続き必要
     - mod 側は DLSS 0.72 と Compat Patch 0.72 が必要。v0.6 のインストーラーは MO2 の modlist や起動設定を書き換えるので使わず、必要な MOD だけ手で入れる
  10. ショットガンがケースの弾でリロードできない問題の修正（2026-11-14）：`CWeapon::GetAmmoCount_forType` がバッグとベルトしか数えず、ケース（`CInventoryContainer`）の中の弾を数えていなかった。弾を取り出す `CInventory::GetAny` はケースの中も探すので、数と実際が食い違っていた。持ち歩いているケースの中の弾も数えるようにした
  11. Quark Engine（quark-engine-stalker）の gamedata 側の高速化を移植（2026-11-16）：`axr_main.script`（コールバックの呼び出し順をキャッシュ）、`dxml_core.script`（タグの解析結果をキャッシュ、どのMODも開かないXMLは Lua で解析し直さない、ファイルリーダーを閉じる）、`aaaa_script_fixes_mp.script`（スコープ判定のソートをキャッシュ、アノマリー処理でカメラ位置とミュータント位置を1回だけ読む）、`_g_patches.script`（IsWeapon/IsLauncher）。Quark の gamedata は古い版が土台なので丸ごと差し替えず、`QUARK:` の部分だけ移した。メインスレッドのコア固定（`cpu_placement`、`orchestration_threads`）は本家 v0.6 にすでに入っていて動作確認済み
  12. 被弾跡（スケルトンのウォールマーク）のクラッシュ修正その2（`054608592`、2026-11-17、Actions 44036170978）：`CKinematics::ClearWallmarks` で、エンジン側（`CWallmarksEngine`）の一覧からもそのモデルの被弾跡を消す。モデルがプールに戻る（Depart）・削除されるときに残り、スコープの PiP 描画中に `CKinematics::RenderWallmark` で落ちていた
- **入れていないもの（不要になった）**
  - 屋内銃声の修正：本家に取り込み済み
  - デバイス所持で FG が止まる修正：本家の FG（`FrameGeneration.cpp` の `Eligible()`）にはその停止条件がない
  - Fomok の Personal FG 一式（DX11 から DX12 提示のブリッジ、スコープ/PiP の FG 修正）：本家の DLSS 0.71 の仕組みに置き換え
- **ビルド**：`.github/workflows/goyu-build.yml`（push で自動。成果物 `GOYU-Engine-v051-SquaredAway-DX12`）
- **入れ方**：本家 v0.5.1-dev のパックを先に入れ（Streamline や FSR の DLL、DLSS 0.71 の MOD が必要）、そのあと bin と db をこの成果物で上書き
- **ユーザー環境での設定（2026-11-06 確認）**：RTX 5070 / Ryzen 7 9800X3D / 2560x1440。FG は **DLSS 3x**、画質は **Quality + プリセット K** で運用
  - FG の動作はログで確認済み（`Interpolation enabled (3x)`、PostPresent の `presented=3`）
  - `r__framelimit` は FG 後の**表示フレーム数**にかかる（Reflex の上限 = 倍率 / limit）。上限 149 のままだと 2x でも 149 で頭打ちになる。今は 499（最大 500。2000 にする本家コミットは外している）
  - 3x/4x では元の描画が大きく落ちる（3x で約 50、4x で約 30）。VRAM 予算を下げても変わらなかったので、5070 での FG 処理の負荷と判断
  - ゲーム内の FPS 表示は描画フレームのみ。表示フレームは NVIDIA オーバーレイで見る
  - `r_fg_diagnostics 1`（起動時に確定）で PostPresent の `presented=` がログに出る
  - 既知・対応しない：PiP スコープを覗いて動かすとざらつく（本家ではスコープ映像が時間方向の再構成を通らない。Fomok 版の PiP 修正は移植していない。ユーザー了承済み）
- **MO2 の構成（2026-11-06）**：本家パックの 3（Compat Patch remerged 0.71）、4（core v0.5.1）、6（Scope Effects Guard v0.5.1）、Add-on（RC7、Glossy、Better Beef、Anti-Lag、Viper 2）を有効。GSquared.Away.FG.UI.Scope.Patch、GSA031、GDLSS FSR3 Compatibility Patch、旧 G6、旧 3/4/5 は無効。変更前は `modlist.txt.before_v051`
- **旧ブランチ**：`sa-fg-v04-bc031` / `freelook-keep-view`（Fomok ベース、AnomalyDX11AVX.exe）。下の記録はその時代のもの

## メインエンジン：`goyu-v051-painter`（2026-11-18〜、BloodEngine / Painter V13 入り）

- **2026-11-18 からこのブランチがメイン**（ユーザーの決定）。普段はこれを使う。エンジンの追加機能や修正は、基本的にこのブランチだけに入れる
  - `goyu-v051`（Painter なし版）は予備として残す。わざわざ同期しなくてよい。戻すときはその成果物で bin を上書きし、Painter v13 / v13_gfy_v6 を MO2 で無効にする（BloodEngine が無いと V13 は動かない）
- 元：ユーザーが渡した BloodEngine_f14n_source.zip（demonized 3470feeb 上のパッチ）。`git apply --3way` で当て、R3 は除外。衝突 156 か所を解決（DLSS/FG/PiP/LuaJIT 割り当ては自前を残す。xr_alloc に Painter 用の互換シムを追加）。`goyu-v051` の中身はすべて含む
- ビルド：`gh workflow run goyu-build.yml --ref goyu-v051-painter`（push では動かない）。成果物名は `GOYU-Engine-v051-DX12-DLSS5-SA-POTZ-<ビルド日(JST, yyyy-MM-dd)>`（goyu-v051 の `GOYU-Engine-v051-SquaredAway-DX12` と区別するため 2026-11-18 に変更。日付はユーザーの希望）
  - 新機能や修正を入れたときは、このメモにも日付つきで記録する
  - 1〜4回目：重複宣言、include 不足、RecreateSkeleton の移植、weapon_grip_kinematics.h の追加で修正
  - 5回目：Actions 44280594040 で**ビルド成功**、ゲーム内で動作確認済み（2026-11-18）
- MOD 側：Painter v13（本体）＋ Painter v13_gfy_v6（GFY V6 用モデルパック、meshes\painter と設定だけ）。旧「Painter of the Zone OVERHAUL」は無効
  - V13 本体には Painter と無関係なシェーダー（SSS 21 系の ssfx_*、BloodEngine 用 DLSS、Glossy の deffer_impl_flat など19個）が入っていて、SSS 23 や Compat Patch 0.721 と食い違って起動時に落ちる。MO2 で Hide 済み（`.mohidden`）
  - 生きている NPC に傷が付かなかった：Painter は `grok_bo.script` から防具貫通の結果（`set_painter_armor_penetrated`）を受け取る。GAMMA Sin Resistance Removal の grok_bo が優先されてその処理が無かった。Sin 版に貫通結果を渡す数行を足したものを GOYU All-in-One に置いた（ダメージ計算は不変）
  - ヘッドショットの大きいスタッター：血のテクスチャの先読み上限（MCM → Performance → Texture preload budget、初期 256MB）から溢れた分をその場で読むため。1024MB を勧めた
  - 2026-11-19：エンジンの息切れ音（`CActor::shedule_Update` の `m_HeavyBreathSnd`、Limping 時にループ）をオン・オフするコンソール変数 `g_actor_heavy_breath`（既定 1）を追加。Dynamic Realistic Breath の音が鳴っている間だけ、GOYU All-in-One のスクリプトが 0 にする
  - 2026-11-21：本家（smoke）v0.7.1-dev から A-Life の修正2件を cherry-pick。`d43429664`：`alife_schedule_registry.h` の `use_time_limit` が `true` のままで、2回目以降の更新で常に時間切れになり、オフラインの部隊とスマートテレインが一切更新されなかった（拠点で NPC が棒立ち、湧かない、届け物タスクの相手が見つからない）。`false` に戻し、Smart tail QoS も既定オフ。`fbc658c27`：`CALifeUpdateManager::set_process_time` が graph() にマイクロ秒のまま渡していたのを秒に直す（Painter 版 Actions 44867654930）。切り分け用に Painter なしの `goyu-v051` にも同じ2件を入れた（`aa5f31aa1`、Actions 44877130573）
  - 2026-11-21：Painter V13 の 11/19 更新に対応。新しい V13 は他 MOD のシェーダー・スクリプトのコピーを持たず、`configs\painter_source_edits\*.txt` の小さな編集（`@file` / `@replace`〜`@with`〜`@end` / `@after`〜`@insert`〜`@end` / `@prepend`〜`@end`、空白と改行を無視して照合）をエンジンが読み込み時に当てる方式になった。11/19 版のエンジンのソースは未公開なので、書式から自前で実装（`src/xrCore/PainterSourceEdits.cpp`、`CLocatorAPI::r_open` の後でシェーダーとスクリプトにだけ適用。合わない編集があればそのファイルは元のまま、ログに `[painter edits]`）。名前に `upscaler` を含む編集ファイルは BloodEngine 自身の DX11 DLSS 用なので読まない
    - 編集ファイル `painter_v13.txt` はインストーラーが入れる「BloodEngine Upscaler and Edit Files」MOD にあるが、この MOD（と「BloodEngine Bodycam PiP Support Files」）は BloodEngine の exe 用の DLSS シェーダーや axr_main などを含み最上位に置かれるので無効のまま。`painter_v13.txt` だけ GOYU All-in-One の同じ場所に複製する。Painter を更新したら複製し直す
    - GOYU の複製からは `deffer_grass.vs` の編集を削除済み（2026-11-21）。GOYU の DLSS core 版の deffer_grass.vs は自前のインスタンシング（DT_INST）と wave_prev を持っていて、当てると wave_prev の二重定義と #if の不一致でシェーダーのコンパイルエラーになった。複製し直すときもこの削除を引き継ぐ
    - Atmospherics 2.69 RC8.1 に更新（2026-11-23）。RC8 は自前の effects_wallmark_blood.ps（ディザ＋Atmos のマテリアルコード）を持ち、Painter の編集が合わない。GOYU All-in-One に `configs\painter_source_edits\goyu_painter_atmos_rc8.txt` を追加し、RC8 版に Painter の血の陰影（`painter_shade_blood`、勾配クランプ、熱の出力 SV_Target1）を当てつつ RC8 のディザとマテリアルコードを残す。他の版では一致せず何もしない。RC8 では ssfx_ao / ssfx_il / ssfx_sss_ext の DLSS 再投影の編集も合わないが、元のまま使われるだけ。Pack の「Add-on - Atmospherics RC7 users」は RC8 にもそのまま使える（本家インストーラーの判定と同じ）
      - 追記（同日）：Painter の `painter_wallmark_mask.ps` は effects_wallmark_blood.ps の main を名前を変えて `p_TL` 1引数で呼ぶので、RC8 用の編集は `#ifdef main` で1引数版（画面位置なし）も出す。RC8.1 の pbr_settings.h に `METALNESS_THRESHOLD` が無く、ボディカメラ/PiP のスコープガラス（`scope_glass_pbr_material.h`）がコンパイルエラーになったので、同じファイルで RC7 の値 0.125 を `#ifndef` で先頭に足す
      - Glossy Puddles Overhaul 2.6（RC8.1 対応版）に更新。2.5 の pbr_brdf_terrain.h は RC8 途中版向けで RC8.1 では `ALBEDO_AMOUNT` 未定義のエラーになっていた。「Add-on - Glossy Puddles Overhaul users」の deffer_impl_flat.ps を 2.6 の版から作り直し（本家インストーラーの Add-GlossyDlss と同じく `screenspace_mvectors.h` の include と `O.velocity = ssfx_mv_calc(...)` を追加。コメントは Painter の編集と同じ文にして二重に当たらないようにした）
      - Atmospherics RC8.2（2026-11-25）：Glossy 2.6（RC8.1 基準）の pbr_brdf_terrain.h と擬似 PBR ヘッダーの写しが RC8.2 版を置き換えるので、RC8.2 の rain_patch_normal.ps が `terrain_bump_share` 未定義でコンパイルエラー。`goyu_painter_atmos_rc8.txt` に、Glossy 版（`#include "gp_terrain_pbr.h"` がある版）にだけ `TERRAIN_PBR_WET_ROUGH_MIN` と `terrain_bump_share()`（0 を返す＝RC8.1 と同じ濡れ方）を足す編集を追加。Glossy が RC8.2 版を出したら外す
- 粒子の当たり判定のクラッシュ修正（2026-11-27、Actions 45940676395）：死亡後のロードやマップ移動の直後、別スレッドの粒子の当たり判定が、まだ地形の当たり判定ができていない新しいレベルに当たって `CDB::COLLIDER::ray_query` で落ちていた。`CPEDef::ExecuteCollision` で `g_pGameLevel->bReady` までは当たり判定をしない。`ray_query` は tree の無いモデルでは何にも当たらないとして返す
- **BloodEngine 2026112505（Painter V13 11/25 版）を取り込み（2026-11-28、ブランチ `goyu-v051-painter-be1125`、Actions 46096643747）**。ユーザーがソース zip を提供。前回（f14n＝11/17 版、demonized 3470feeb 上）との差を、ファイルごとに「BloodEngine 側の変更だけを古い upstream に載せ直してから」3-way マージした（demonized の 3470feeb→b58698d0 の変更は持ち込まない）。ツールは /tmp/be_plan2.py（作業環境のみ）
  - 入ったもの：炎・燃焼（木・草・死体・火炎瓶・アノマリー、`PainterFire*`・`PainterBurn*`）、静的な血の保存、爆発の傷、葉・木のテクスチャ（`$user$leafwood\`）、シェーダーの並列準備と傷シェーダーのリンク（`PainterParallelShaderLoad.inc` ほか、`x_ray.cpp` の子プロセス `painter_menu`）、物理更新リスト（`physlist`）、クラッシュ時の呼び出し履歴、Painter ログのオプトイン（`painter_log`）
  - Painter の戦闘 AI（`painter_ai/`）は本家で削除されたので、ここでもフックごと削除。`goyu_painter_planner/look/grip/anim` も削除（`goyu_bone_hide_rebuild` と `painter_spawn_stream` は残す）
  - ソース書き換え：自前実装（`PainterSourceEdits.cpp`、`CLocatorAPI::r_open`）をやめ、公式の `PainterSourceEditsCore.h` / `PainterSourceEdits.inl` と公式のフック（ShaderSourceCRC・dx10ResourceManager・r4.cpp の includer・script_storage・ai_script_lua_extension）に置き換え。名前に `upscaler` を含むリストを読まない処理だけ足した。**同じファイルへの全リストの編集をまとめて、全部当たるか何も当てない**ので、GOYU All-in-One の `painter_v13.txt` コピーから `effects_wallmark_blood.ps` の節を外した（RC8 用の `goyu_painter_atmos_rc8.txt` と合わさって全部外れるため）
  - 取り込まないもの：BloodEngine の DLSS/FSR3 関係（表示解像度での3Dスコープ・レーザー、HDR 入力の重複、`DynamicWorldPrev`）、R3、Dlss フォルダ。衝突は GOYU 側（smoke の DLSS/FG/PiP、THM 並列読み込み、tbbmalloc の realloc、renderer_r4 既定）を残した
  - MOD 側（11/28）：Painter V13 を有効、Painter V13 GFY（GFY 1.3 用、V6 ではない）を有効、`Painter v13_gfy_v6` は無効。「BloodEngine Upscaler and Edit Files」と「Painter V13 BloodEngine Settings」（axr_options の丸ごとコピー、違いは `blood/wm/dynamic_wm_enable` だけ）は無効。Painter V13 の `deffer_grass.vs` / `deffer_grass_inst.vs` は GOYU の DLSS 用草シェーダーを上書きするので MO2 で Hide
  - 追加修正（11/28）：ロードが止まる→ Painter のシェーダーを子プロセス（exe を `--painter-compile-input-v1` で起動）に作らせ、上限なしで待っていた。`r__painter_shader_workers`（既定 0＝本体で作る）と、30秒進まなければ諦める処理を追加（Actions 46099964524）。初回（shaders_cache なし）は約340個を作るのでロードが長い。Painter のログ抑制から GOYU の DLSS/PiP/[SHADER-WARMUP] のタグを外した。リソースの `FileDescription` が BloodEngine なので、タスクマネージャーでは BloodEngine と表示される
  - 欠損がほとんど出ない→ ログ（MCM の blood/general/enable_support_log で painter_log が有効になる）で、体データの上限（phys/16、最大 2GB）に対して 2.3〜3.4GB 必要で、NPC の多くが `bind_waiting reason=asset_budget` のまま。解剖データの GPU キャッシュ（VRAM/32＝384MB）も満杯。既定を phys/8・最大 4GB と VRAM/16・最大 1GB に変更し、`painter_asset_cap_mb` / `r__painter_tissue_mb`（0＝自動）を追加（Actions 46108411126）
  - ゲーム内未確認。問題なければ `goyu-v051-painter` に fast-forward する
  - 2026-11-21：NPC・コンパニオンの棒立ち調査。Painter 版エンジン＋Painter の MOD 無効でも再現、Painter なしエンジンでは出ない → エンジン側。MCM の Physical wounds オフ、`painter_lh_ik 0` / `painter_spine_comp 0` では直らない。容疑：BloodEngine のスポーン分割配信（`painter_stream::NativeStream`、通常のスポーン・イベントのパケットを複数フレームにまたがって保留する。ログに AMP の `REJECT child` / `parent not found` が多い）。切り分け用にコンソール変数 `painter_spawn_stream`（既定 1、0 で従来の処理。レベル生成時＝ロード時に読む）を追加
    - `painter_spawn_stream 0` でロードしても直らなかった（ログで 0 を確認）。次の切り分け用にコンソール変数を追加（既定はすべて 1＝Painter のまま）：`goyu_painter_planner`（行動計画への Painter 戦闘 AI の登録。NPC の生成時に読むのでロードし直す）、`goyu_painter_look`（視線・旋回速度の上限、頭の不感帯、体の傾き）、`goyu_painter_grip`（武器の位置：グリップ骨が非表示なら更新しない処理、左肩構え）、`goyu_painter_anim`（上半身と脚の同期、左肩構えの上半身、移動速度の倍率）。`[painter edits]` のログはファイルごとに1回だけにした
    - **原因判明（2026-11-21）**：`goyu_painter_look`。Painter の戦闘 AI 用の視線調整（体の旋回 120°/秒・頭 150°/秒の上限、頭の不感帯 2°、`painter_look_*_deg`）が、戦闘 AI がオフでも全 NPC にかかっていた。不感帯は敵を見ているときは効かないので戦闘は正常で、スクリプトで動く非戦闘時（拠点・コンパニオン）だけ止まっていた。`sight_manager.cpp` で、Painter の戦闘 AI がその NPC を動かしているとき（`painter::combat::engine::owns`）だけかけるように修正。他の3つ（planner / grip / anim）は無関係と確認
  - 2026-11-21：本家（smoke）main の v0.7.2-dev（`0aac46a7f`）をマージ。クラッシュ修正（パケットあふれ、セーブ、死体の武器、弾種・グレネード種の範囲外、当たり判定なしのアイテム、解像度変更、シェーダーなしのパーティクル、Lua カメラ API）、消えたサーバーオブジェクトのスポーンを捨てる、NPC の聴覚・敵キャッシュ・拾得ハイライト・LOD・LTX/DLTX 等の高速化、True PiP の改善、テクスチャ常駐を既定オフ（`r__tex_res_budget_target 0`）、エラーログ 2.2 ほか。衝突6か所：SkeletonCustom.cpp/.h と WallmarksEngine.cpp は Painter が書き換えているので GOYU 側（本家の `7330e0256` の骨 ID チェックは入れない）、起動画面は GOYU 側、dx10ResourceManager_Resources.cpp は本家側（武器が真っ黒になる修正と同じ内容）、Level.cpp は Painter の `PainterDispatchSpawn` に本家 `45eea30a2` の「サーバー側で消えた・入れ替わった実体は出さない」を `return false` で移植。本家の「全プロジェクトを AVX 向けに」（`946a3cb8d`）の vcxproj 変更は戻して AVX2 のまま
  - 2026-11-23：ミュータントを解体すると死体が一瞬持ち上がる問題。Painter のマージで入った `CScriptGameObject::set_bone_visible` の「骨を隠したら物理シェルを作り直す」（本家 2026.11 由来、`RecreateSkeleton`）が、GAMMA の解体で部位の骨を隠すたびにラグドールを作り直していた。コンソール変数 `goyu_bone_hide_rebuild`（既定 0＝作り直さない、従来の X-Ray と同じ）を追加
  - 2026-11-24：Quark Engine v1.5.2（2026-11-22）から単独で動く修正を移植（`7fe1ffa4f`）：ヒット記憶の null ガード、死亡アニメの blend がないとき ragdoll にする（`imotion_position`）、オフラインで死んだ死体を横たわった姿勢から ragdoll にする、未知のゲームマテリアルの骨は default_object、共有文字列の掃除を1パスに（長時間プレイ後の終了・レベル切り替えの数秒の固まり）、bullet_on_update の受け手がいなければ弾ごとの Lua 呼び出しを省く（`axr_main.callback_has_listeners` を repo の gamedata に追加）。Quark のスレッド化（A-Life・草・影）、QUARK-PANEL、独自 DLSS は入れない
    - demonized 2026.11.9〜11.22 から修正を cherry-pick：sound_object の取得関数と set_position のガード（0667d7544、d215e02fd）、level.add_call が失敗したときのログ（36cc443a5）、スマートカバーの x64 バッファサイズ（5832afdcc）、run_string の長いチャンク（88c531a54）、マルチバイトのロード画面ヒントの折り返し（bedf42909、日本語に効く）、警告修正2件、古いスタッシュ ID の修正（2af60bdba、gamedata）。12936feba は衝突のため見送り
  - 未確認：傷の中が空洞で地面が見えることがある（ショットガンで断面ごと消えた仕様か、内側の描画が出ていないのか未判別）

## エンジン（旧：sa-fg-v04-bc031）

### リポジトリ

- **フォーク**：https://github.com/goyu319/xray-monolith-inventory-edits
- **ブランチ**：`sa-fg-v04-bc031`
- **リモート**：

  | 名前 | リポジトリ |
  |---|---|
  | fomok | Fomok/xray-monolith-inventory-edits |
  | bodycam | asuparabekon/xray-monolith-bodycam |
  | origin | smoke-0n-the-water/stalker-dlss-fg-bodycam-pip |
  | fork | goyu319 |

- **注意**：クラウドの作業セッションで直接クローンした場合、`origin` は goyu319 のフォークになる
- **Actions の手動実行**：`amp-bodycam-build.yml` は workflow_dispatch に対応。push で自動ビルドされるのは `sa-fg-v04` と `sa-fg-v04-bc031` などだけなので、別ブランチは `gh workflow run amp-bodycam-build.yml --ref <ブランチ>` で動かす
- **ビルド**：GitHub Actions の `.github/workflows/amp-bodycam-build.yml`
  - 成果物の名前は `Squared-Away-DLSS-FG-v04-Bodycam031-DX11-AVX`
  - 作業環境からは成果物をダウンロードできない。ユーザーに Actions のページから取ってもらい、Anomaly の `bin` フォルダに上書きしてもらう

### 構成（ベースの上に順番に重ねたもの）

1. **ベース**：Fomok の「Squared Away + Bodycam + DLSS + FG」（コミット `fa1b97c3`）
2. **smoke-0n-the-water v0.4**：TBB の導入、テクスチャ常駐管理（Texture Residency）、tex_wait_log など
3. **Immersive Bodycam 0.3.1** のマージ（タグ `2026.10.25-bodycam-mt`、コミット `944d3dd84`）
4. **Vektor のカクつき修正**（`42641cbad`）
5. **自前修正：武器が真っ黒になるバグ**（`470591042`）
   - 場所：`dx10ResourceManager_Resources.cpp` の QueueTextureSwap
   - 修正内容：テクスチャは staging にせず読み込む。SRV を作れなかった差し替えは捨てる
6. **v0.4.1 の VRAM 自動調整**（`fabe7077c`）
7. **自前修正：屋内銃声のバグ**（`c357abf32`）。下の「屋内銃声バグ」を参照
   - Actions の実行 41194604813 でビルド成功、ゲーム内で直ったことを確認済み
8. **自前修正：デバイス所持で FG が止まるバグ**（`d456ce7`）。下の「デバイス所持で FG が止まる件」を参照
   - Actions の実行 41274692429 でビルド成功、ゲーム内で直ったことを確認済み（2026-11-01）。`sa-fg-v04-bc031` にマージ済み

### 屋内銃声バグ（2026-10-31 に解決）

- **症状**：Spatial Audio Rework（SAR）の屋内用銃声（`*_indoor`）に切り替わらず、建物の中の銃声がおかしくなる
- **原因**：`src/xrGame/HudSound.cpp` の `HUD_SOUND_COLLECTION_LAYERED::PlaySound`
  - `alias_to_play` が、`{ }` の中だけで有効な文字列 `xr_string new_alias` を指したままになっていた（ダングリングポインタ）
  - このバグは元のコードに前からあった。v0.4 でメモリ管理が tbbmalloc（`PURE_ALLOC_TBBMALLOC`）に変わり、捨てたメモリがすぐ再利用されるようになったので表に出た
- **修正**：`xr_string new_alias;` を関数の最初に移し、`{ }` の中では代入だけにする
  - 中で `xr_string new_alias = ...` と宣言し直すと、同じ名前の別の変数ができて、バグは直らない
- **上流への反映**
  - v0.4 の作者に報告し、修正が取り込まれた
  - 公式の v0.4.1 リリースのファイルは、2026-10-31 21:00 頃（日本時間）に同じタグのまま差し替えられた
  - その AnomalyDX12.exe（PE タイムスタンプ 11:59 UTC）を逆アセンブルし、修正が入っていることを確認済み
  - アップデート版の zip に入っているのは DX12 の exe だけ。フルパックの DX11 exe は未確認
- **パフォーマンスへの影響**：なし

### デバイス所持で FG が止まる件（2026-11-01 に解決）

- **症状**：ガイガーや探知機を手に持つと、FG オンで約 150FPS → 約 100FPS（FG オフと同じ）に落ちる。画面の有無に関係なく全デバイスで起きる。Fomok の DLSS 版の頃から発生
- **原因**：FG が意図的に止められていた。描画負荷ではない
  - ログに `[Personal FG] UI content flags=0x15` → `Suspended for embedded item/camera UI.` → `[DLSS FG] Interpolation suspended.` が出る
  - `src/Layers/xrRenderPC_R4/Dlss/PersonalFrameGeneration.cpp` の `Eligible()` が、flags の `0x1`（手持ちアイテムの 3D UI）で FG を止めていた
  - `0x1` は `CCustomDevice::has_item_3d_ui_content()`（`m_ui && IsWorking()`）で立つので、画面のないガイガーも対象になる
  - この判定は Fomok のコミット `a2bc697`（2026-10-18）由来
- **修正**：
  - `Eligible()` の停止条件を `(1u | 2u | 8u)` → `(2u | 8u)` にした
  - `ProtectEmbeddedUi()` の対象を `4u` → `(1u | 4u)` にした。デバイス画面の UI を、HUD attachment と同じアップスケール後のネイティブ描画パス（HUDless のコピーより後）に回すため
  - ユーザー環境では通常時の flags が `0x14`（`4u` が常時立っている）なので、デバイス UI は以前からこのパスで描かれていた
- **確認ポイント**：ログに `Suspended for embedded item/camera UI` が出ないこと。Veles などの画面付き探知機で、画面の縁にちらつきやゴーストが出ないこと
- 未対応：item attachment（`0x2`）と camera UI（`0x8`）は、まだ FG を止める

### 反響（EFX）について

- 反響を処理するエンジン側のコード（xrSound）は、Fomok のベースや公式 v0.4.1 と同じ
- **反響が起動しているかの確認**：ログに `SOUND: OpenAL: EFX supported` が出ていれば機能は起動している
- **EFX はゲーム起動時にしか準備されない**
  - SAR は、ゲームに入ってから `snd_efx 1` と `snd_efx_reverb_overwrite 1` を設定する
  - そのため、`snd_efx` がオフの状態で起動していた場合は、一度再起動するまで反響が効かない
- **SAR の MCM で ray debug をオンにしているあいだは、反響を一切かけない**（`sar_main.script` の 344 行目）。反響エディターがオンのときも同じ
- **切り分け方**：コンソールで `snd_efx_reverb_overwrite_gain` の値を屋内と屋外で比べる。変わらなければ SAR が反響を更新していない
- ユーザーの環境では反響は正常に動いている

## DLSS / NR（OptiScaler の NR フォーク、wilsjo2 版）

- NR を使うには `Dx11Upscaler=dlss_12` が必要。ただの `dlss` では NR は動かない
- NR のプリセット 2（Optimized）を使うには、NR ランタイム 310.9.16 が必要
- ini で preset 2 に設定済み。描画負荷は 1.95ms まで下がった

## 進め方の決定事項

- ユーザーへの返答は**日本語**でする（英語に戻らないよう注意）
- MOD 作者や Discord 向けの文は、英語の文に日本語の要約を付けて出す
- テキストを書き換えるときは、改行コード（CRLF）を保つためにバイト単位で扱う
- エンジンを修正したら、フォークに push して Actions でビルドし、ユーザーがゲーム内で確認する
- 上流（v0.4 の作者）に報告するときは、原因と修正の最小限の差分を伝える

## 2026-11-29: 本家 v0.7.3-dev をマージ（ブランチ goyu-v051-painter-v073、Actions 46249430059 成功）
- BloodEngine 11/25 合流版（goyu-v051-painter-be1125）の上に v0.7.3-dev（56 コミット）をマージ。衝突 5 か所は両方残した（ssfx_upscaling_setup と Painter の fire scope 定数、shader_prewarm と PainterPrepareLevelShaders、AVX2 のまま XrProfilerDefines を追加）
- mod 側：パックの変更分だけ手で上書き（G1：scope_3dss_common.h / scope_glass_pbr_material.h / slopray_condlist_guard.script、3：st_monolith_dlss.xml / modxml_dlss_options.script / svp_*、4：deffer_grass.vs、6：zzz_pip_scope_effects_off.script、Better Beef 用アドオン：z_beefs_nvgs.script）。元のファイルは各 MOD の _goyu_backup_before_v073
- G1 の _engine_copies_backup に移したスクリプト（エンジン db の版を優先）は戻していない
- Glossy 2.7 は RC8.2 用の terrain_bump_share を自分で持つので、goyu_painter_atmos_rc8.txt の代わりの定義を削除
- 未完：RC8.2 用アドオン（Add-on - Atmospherics RC8.2 users）の zip がユーザーのパックに無く、RC7 用のまま
- 2026-11-29：コンソールコマンド `snd_npc_step_volume`（0〜4、標準 1）を追加。プレイヤー以外の足音の音量に掛ける（step_manager.cpp の play_next）。音量は距離減衰の上限として働くので、遠くの足音や snd_gain_limit に当たる近くの足音は変わらない。ユーザーは 1.3
- 2026-12-01：コンソールコマンド `g_goyu_laser_aim`（0/1、標準 1）を追加（HudItem.cpp の CHudItem::Ray）。Bodycam のカメラデカップリング中、銃とレーザーが画面上で振れても弾が画面中央付近に飛んでいた。銃身の延長線を HUD の投影で画面に写した点（レーザーの点の位置）を通る視線の先へ弾を向ける。一人称で aimpos が有効な武器だけ。初版は Device.mView で写していて効かなかった（標準の hud_to_world はアフィン逆行列なので方向の変換自体は正しい）。HUD はフレーム頭の Device.mViewHud で描かれ、Bodycam のデカップリングが後から mView を書き換えるので、HUD 側は mViewHud で写す。2 にすると 1 秒ごとにログ（[GOYU laser aim]）。2 版目もログが 1 行も出ず、aimpos が無効（弾を画面中央へ向ける）だったと判明。ApplyAimModifiers が barrel_matrix を中央向きに書き換えるので、描かれた銃身（CWeapon::GoyuDrawnBarrel）から計算し、aimpos の条件も外した
- 2026-12-01：3 版目のログで原因確定：腰撃ちの弾が画面中央へ行くのは、武器の ltx の `aimpos = false` で AimposActive が偽になり、ApplyAimModifiers が弾を中央へ向けていたため（g_aimpos は on）。`g_goyu_force_aimpos`（0/1、標準 1、HUDManager.cpp）で武器の aimpos を無視する。g_goyu_laser_aim は計算が誤り（m_item_transform は HUD 空間で mViewHud を掛けても画面位置にならない）なので標準 0 にした
- 2026-12-01：g_goyu_laser_aim と g_goyu_force_aimpos はソースから取り消した（ユーザーの希望で今日の変更前に戻す）。force_aimpos では aimpos=false の武器（USP タクティカル、Beretta 1301）の弾が真横に飛んだ。これらの武器は HUD の発射ボーンの向きが銃身と合っていないので aimpos=false になっていると考えられる。使う exe は Actions 46269253846（2026-11-29、v0.7.3 合流＋snd_npc_step_volume）
- 2026-12-01：HUD セクションの `goyu_fire_direction`（発射ボーンから見た銃身の軸）を追加（Weapon.cpp の CWeapon::GoyuFireDirection / RayTransform、HUDManager.cpp の AimposActive）。Kmack の Beretta 1301（通常/tac）と USP45 Compact はモデルの銃身が骨の X 軸で、エンジンは Z 軸で撃つので aimpos=false で隠していた（モデルの骨を ogf から読んで確認）。この項目がある武器は弾を銃身の軸に回し、aimpos=false でも銃身の向きに撃つ。設定は AIO の mod_system_zzzzzz_goyu_fire_direction.ltx（1, 0, 0）。古いエンジンは項目を無視する
- 2026-12-01：コンソールコマンド `snd_rain_indoor_volume`（0〜1、標準 0 = 本家どおり）を追加（Rain.cpp、xr_ioc_cmd.cpp）。雨のループ音は「雨量と風 × 頭上の空の見え具合（hemi）」で、屋内ではほぼ 0（下限 10%）まで下がる。この値を hemi の下限にして、屋根の下でも雨音を残す。ユーザー向けのおすすめは 0.3
- 2026-12-03：本家 v0.7.4-dev（34 コミット、安定性リリース）を同じブランチにマージ。衝突は Weapon.cpp だけで、本家の CWeapon::ShadowHoldXForm（一人称の影で銃を影の手に合わせる）をそのまま追加。ほかは PiP の事前確保（ロード後のカクつき）、ログ・ini・NET_Packet・スケジューラー・FS のクラッシュ修正、NaN を拒むコンソール値など
- 2026-12-04：ガスマスクのシェーダー（blender_gasmask_dudv.cpp）にテクスチャを 4 枚追加：s_goyu_gfx_glass / _n / _refr / _vig（shaders\gasmasks\goyu_glassfx*.dds）。Fallout 4 の Gasmask Overhaul（iDeadSea）の GlassFX（傷と汚れ、ガラスの法線、縁の屈折、ビネット）を AIO の gasmask_dudv.ps で再現するため。テクスチャ本体と強さ（Shader Bus の goyu_glassfx、血しぶきは goyu_gfx_blood0/1）は AIO 側。シェーダーは屈折マップが入っているか確かめてから使うので、古い exe や dds が無い場合は何も変わらない
- 2026-12-06：smoke v0.7.5-dev / v0.7.6-dev は全マージせず必要な修正だけ取り込み。v0.7.6 は本家 monolith 2026.11.27 を含み、Painter の改造と 32 ファイル（Level.cpp・WallmarksEngine・device.cpp など）で衝突するため。取り込んだもの：22d724799（NPC の持ち替えで CActor_OnChangedSlot を呼ばない、3DSS の引っかかり対策。このブランチには CInventory::Update の 1 か所だけ）、da10ea885（PiP 初回エイムの Reference パスをロード画面で準備）、ccce4db32（ODE contactp の起動時クラッシュ対策）。不要・見送り：872679d18（A-Life 時間予算の単位は同じ修正が既にある）、7c0064fbc（solve_hand_ik は 11.27 で入った関数でこのブランチに無い）、2ad605882（LuaJIT のバージョンが違う）、ea2baca90（11.27 マージ由来のクラッシュ。PHCommander の update 中 remove は古いコードにもあるが、発火しやすくしたのは 11.27 のスクリプトアタッチメント物理）
- 2026-12-08：[GOYU memdiag] 診断ログ追加。同じ起動中にセーブを2回以上ロードすると private が 15GB→30〜36GB に増え、ページングで FPS 3・CSheduler::ProcessStep クラッシュ（12/1・12/7・12/8 のログ）。原因特定用に CLevel 破棄の前後と、ゲーム中30秒ごとに private/working set、テクスチャ（VRAM 側と RAM staging）、Lua、クライアント/ALife オブジェクト数、Painter 資産を 1 行で出す（Level.cpp GoyuMemDiag、IRenderDeviceRender::ResourcesGetTextureBytes、PainterVoxelLive_impl.h GoyuPainterResidentAssetBytes）。
- 2026-12-08：memdiag の結果、沼地（daddysave）でテクスチャが計 17GB（VRAM 側 1,200 枚 4.9GB＋一度も描かれていない RAM staging 5,500 枚 12.3GB）、private 25〜26GB。r__tex_evict_enabled 1 のとき、一度も描かれず読み込みから r__tex_evict_age_frames 経った staging テクスチャは参照が残っていても Unload する（ResourceManager.cpp EvictStalledTextures、CTexture::dwLoadedFrame 追加）。再度描かれたら apply_load で非同期に読み直す。解放時に [TexEvict] released ... をログに出す。
- 2026-12-10：ロード直後のクラッシュ（access violation read 0x58、xr_delete<CPS_Instance> ← CParticlesAsync::Start、l06_rostok autosave）。パーティクルワーカーが ps_active を回している最中にメインスレッドが destroy_particles / UpdateParticles で ps_active を clear・erase して、ワーカー側で最後の参照が外れていた。IGame_Persistent に ps_active_lock（xrCriticalSection）を追加し、CParticlesAsync::Start のループ全体と、メインスレッドの ps_active 変更（UpdateParticles の insert/erase、destroy_particles）をこのロックで囲んだ。
- 2026-12-11：GAMMA 0.9.5.1（Demonized exes 2026.11.27）に合わせて、smoke v0.7.6-dev（本家 2026.11.22〜11.27 を含む。11.27 タグとの差は README の 1 コミットだけ）を新ブランチ goyu-v051-painter-mt1127 にマージ。衝突 32 ファイル。方針：Painter／BloodEngine の処理は残し、本家側の PROF_CAT・新関数・修正を足す。WallmarksEngine.cpp/.h は Painter 版のまま（本家の write_bounded による頂点バッファ超過修正は Painter の大きいマーク用ステージングで対処済み）。Level.cpp の先読みスレッドは Painter の _beginthreadex と WaitForPrefetch のまま、本家の終了イベント（prefetch_thread_done）も作る。lights_render.cpp の hud_light_apply は本家で position_internal 方式に置き換わったので削除。script_game_object の bone visibility は GOYU 版（goyu_bone_hide_rebuild）に本家の IPhysicShellCreator ガードを追加。hud_fov の上限は 1.5 のまま。重複した RecreateSkeleton と SetMaterial(LPCSTR) を 1 つにした。
- 2026-12-11：mt1127 マージ後、DLSS が最初のフレームで「Invalid DLSS input resources (0x80070057)」で止まる。診断ログで、色・深度・動きベクトルの大きさと形式は正しく、GetDevice が返すデバイスだけが HW.pDevice と別オブジェクトと判明（DLSS 側が HW.pDevice で作る scene depth でも同じ）。DlssD3D11.cpp / Fsr3D3D11.cpp の Validate からデバイスの比較を外した。原因（何が HW.pDevice とリソースのデバイスを分けたか）は未特定。
- 2026-12-11：ブランチ goyu-v051-steamaudio。Bodycam v0.4.1（asuparabekon/xray-monolith-bodycam, c8f406d5d）から Steam Audio を移植。src/xrSound は Bodycam 版で丸ごと置き換え（ゲーム側/描画側に分かれたエミッタ、音声スレッド、44.1kHz 以外の OGG のリサンプル、Steam Audio）。smoke 由来の xrSound 独自機能（sound_sources.bin ヘッダキャッシュとプリウォーム、occlusion stagger、snd_direct_stereo / snd_gain_limit）は落ちた。vcxproj は GOYU のビルド設定（AVX2, XrProfilerDefines）に Bodycam のファイル一覧を差し込んだ。3rd party/steam_audio_serialization, zstd, OpenAL-new の 4 ファイル, sdk/include/steamaudio, sdk/binaries/phonon.dll（パッチ版）を追加。ゲーム側：steam_audio_console.cpp, gunfire_tails.*（屋内テール）, HudSound / WeaponMagazined のフック, step_manager の足位置, x_ray.cpp の set_listener_object, imgui のデバッグ表示。ベイクモード（-steam_audio_bake）と CustomZone の g_up は未移植。ベイクデータは MO2 の「Xray Monolith Bodycam Steam Audio Cache」を使う。CI は phonon.dll を bin に同梱。
- 2026-12-12：Bodycam v0.4.1 のベイクモードを移植。x_ray.cpp の起動直後（InitSettings の後）に -steam_audio_bake <level> / -steam_audio_bake_coarse <level> を追加：GMLib.Load(false)（ペアを作らずマテリアルだけ読む。GameMtlLib.h/.cpp に pairs 引数を追加）で素材表を作り、SteamAudio::BakeLevel（xrSound 側は 12-11 の置き換えで既にある）を呼んで終了する。結果は appdata\steam_audio_cache\<level>.bin と .coarse.bin。使い方は docs/STEAM_AUDIO.md。
- 2026-12-12：k02_trucks_cemetery のロード直後のクラッシュ（access violation、CModelPool::DeleteInternal の V->Depart、DeleteQueuedDeffer から）。DeleteQueuedDeffer は deffered_del_lock を持ったまま ModelsToDeleteDeffer を範囲 for で回していたが、パーティクルグループの削除（~CParticleGroup → SItem::Clear → model_Delete_Deffered）が同じリストに子を push_back し、リストの再確保で解放済みメモリを読んでいた（同じスレッドなのでロードは再入できる）。キューをロック内で swap して取り出し、ロック外で削除し、その間に積まれた分を次の周回で消す（最大 16 周）。以前は子が clear で捨てられて解放漏れになっていた分も消えるようになる。
- 2026-12-12（続き）：上の修正後も同じセーブ（k02 autosave）のロード直後に DeleteInternal で落ちた。キューに入った時点で既に解放済みの粒子ビジュアルが原因と見て、ParticleVisualRegistry.h（生きている CParticleEffect / CParticleGroup のアドレス集合、ctor/dtor で登録・削除）を追加し、DeleteQueuedDeffer は集合にないポインタを触らずに飛ばして「! [ModelPool] deferred delete skipped ...」をログに出す。根本原因（誰が先に解放しているか）は未特定。ログに skipped が出たら、その前後で追う。
- 2026-12-12：テクスチャの RAM 解放を速くした（ResourceManager.cpp CResourceManager::EvictIdleStaging、r4_R_render.cpp、コンソール r__tex_staging_age_frames 0〜36000、標準 600、0 で無効）。ロード直後に staging（RAM 側、未描画）テクスチャが約 6,500 枚・14〜15GB まで膨らみ、既存の EvictStalledTextures は r__tex_evict_batch_size 枚ずつ r__tex_evict_interval フレームごとなので一周に数分かかり、その間 private 40GB・working set 3〜4GB でページングしてスタッターしていた（l03_agroprom を 3 回、計 7 回ロードした 12-12 のログ）。60 フレームごとに全テクスチャを回り、読み込みからも最後の描画からも r__tex_staging_age_frames 経った staging だけ Unload する（r__tex_evict_enabled 1 のときだけ）。解放時は [TexEvict] released ... (full sweep) をログに出す。
- 2026-12-13：死亡後のロード直後のクラッシュ（l06_rostok、R_ASSERT !HasMapLocation(sname, id)、CMapManager::AddRelationLocation ← CActor::NewPdaContact ← CPda::feel_touch_new）。同じ相手に同じ種類の関係スポット（例：deadbody_location）が既にあると、元の Monolith のコードは R_ASSERT で落とす。既にあればそれを返して重複を作らないようにし、「~ [MapManager] relation spot ... already exists, reusing it」をログに出す（map_manager.cpp）。誰が先に付けたか（スクリプトか、ロード時の重複か）はログの行で追う。
- 2026-12-13 確認：12-12 の staging 一括解放は実際に動いた（ロード後に [TexEvict] ... full sweep で 3009MB、3322MB、1144MB を解放）。
- 2026-12-13 確認：AddRelationLocation の修正は効いている（ロードのたびに neutral_location の重複が 8 件出て reusing と記録される。以前ならここで落ちていた）。
- 2026-12-13：l05_bar のロード約 10 秒後に access violation（read 0x20、CSheduler::ProcessStep の xrSheduler.cpp:372、T.Object->shedule_Needed() で vtable が 0）。キューに解放済みの物体が残っていた。internal_Unregister は最初に一致した 1 件だけ消して return していたので、同じ物体が 2 回キューに入っていると 2 件目が残る（m_current_step_obj の場合は Items を見ずに return）。一致を全部消すようにし、2 件以上あれば「! [Sheduler] object %p was queued N times」をログに出す。仮説による修正で、どの物体が二重登録されたかは未特定。ログに queued が出たら前後を追う。
- 2026-12-13（続き）：上の修正後も同じ l05_bar の autosave で、ロード直後（その起動で 1 回目のロード）に同じ箇所で落ちた（xrSheduler.cpp:388）。[Sheduler] queued は出ず、二重登録説は外れ。スケジューラーは mt_scheduler 1 でゲームスレッド上で動き、メインスレッドの破棄と並行する。直前に AMP-C（CInventoryContainer）id=61814 が約 1 秒ごとに net_Spawn/net_Destroy を繰り返している（16:43 の落ちと共通）。次の切り分け：mt_scheduler 0 で同じセーブが落ちるかを見る。落ちなければスレッド間の登録解除の競合。
- 2026-12-13（続き）：mt_scheduler 0 でも同じセーブで同じ箇所に落ちた（スタックは UpdateDeferred ← CGamePersistent::OnFrame、メインスレッド）。スレッド競合ではない。ISheduled の生存集合を追加（ISheduled ctor で登録、dtor で削除。xrSheduler.cpp SheduledLive_*）。Register 時に describe_sheduled の名前を控える。ProcessStep の収集時とバッチ処理時に、生きていない物体の項目は呼ばずに捨て、「! [Sheduler] dropped a queued entry whose object is gone (queue|batch): %p, last registered as '...'」をログに出す。これで落ちなくなるはずで、名前から登録解除せずに消える物体を特定する。
- 2026-12-13 確認（Actions 49088377533）：l05_bar に入っても落ちなくなった。dropped が 4 回出て、4 回とも直前が AMP-C（CInventoryContainer）id=61814 の net_Destroy。犯人はこのコンテナ（Squared Away の持ち運べる箱）で、ロード直後に約 1 秒ごとに net_Spawn/net_Destroy を繰り返し、破棄された古いオブジェクトがキューに残っていた。名前は '?'（Register 時点では describe が空）。根本原因（なぜ登録解除されずに消えるか、なぜ出入りを繰り返すか）は未解決。
- 2026-12-13：l05_bar で商人と話している最中に access violation（read 0x0、CPda::feel_touch_delete PDA.cpp:971 ← Feel::Touch::feel_touch_relcase ← CObjectList::ProcessDestroyQueueImpl）。PDA の H_Parent が CInventoryOwner でない（Squared Away の持ち運べる箱の中に入った PDA。親は CInventoryContainer）のに、actor が持っていたときの接触リストが残っていて、相手の破棄で LostPdaContact を null に呼んだ。VERIFY はリリースで空。feel_touch_new / feel_touch_delete で pOwner が null なら何もしないようにした。
- 2026-12-17：ブランチ goyu-v078（ローカルのみ、未ビルド・未 push）。smoke v0.7.8-dev（6d894ba0：Bodycam 0.4.1、SSS24 移植、Shader Bus v8、Texture Streaming、Atmospherics/Glossy 最新版対応）をベースに、GOYU（fcbfff81 = goyu-v051-sss24 から SSS24 移植コミット 686618a4 を除いたもの。SA、各種修正、Painter 11/25、GOYU の Steam Audio 移植）をマージ。衝突 50 ファイル。方針と主な判断：
  - サウンド一式（src/xrSound、steam_audio_serialization、sdk/include/steamaudio、gunfire_tails、steam_audio_console）は smoke 版。smoke が Bodycam 0.4.1 の Steam Audio を持つため。sdk/binaries/phonon.dll は GOYU のものを残す（smoke には無く、CI で同梱）。step_manager は smoke 版に snd_npc_step_volume だけ足した。x_ray.cpp は smoke 版（frame_camera の値でリスナー更新、ベイクモードも smoke に入っている）
  - AI（visual/hit/enemy memory、agent 系）は smoke の Bodycam 0.4.1 版。GOYU の useful_cached・ペアハッシュのジッターは落ちた。enemy_manager は smoke 版に Painter の生存確認（net_Find と PainterBirthCookie）を足し、Lua 呼び出し後にキャッシュを引き直す
  - テクスチャ：smoke の Texture Streaming。GOYU の Texture Residency（ApplySwap、ResClass、tex_res_* コマンド）は落ちた（smoke が削除済み）。Painter の葉の燃えるプロキシ（apply_leaf_wood、painterLeafView）と surface_set_prepared は残した。Painter ヘッダの flags.bLoading は IsLoading() に直した。壁マークは Painter 版の描画に smoke の texture_stream::hint を足した
  - シェーダー：smoke の compile_vs/ps/gs 関数に painterSourceEdits を入れた。Painter のソフトシェーダー失敗時の処理は、smoke ではコンパイル後に登録するので map からの削除をやめた。ShaderSourceCRC は Painter 版（closureLoad）、smoke の include キャッシュは落とし、resetShaderSourceIncludes は空関数。r4.cpp の D3DCompile は Painter の tear_link を先に試し、通常のコンパイルは smoke のコンパイル画面（shader_compile_screen_run）経由
  - Level.cpp のスポーン処理は Painter の spawn stream（PainterDispatchSpawn）。smoke の 4ms 予算での分散スポーン（deferred_spawn_ids）は使わない
  - xrRender_console.cpp は smoke 版に Painter のコンソールコマンド（painter_fire、r_blood_gpu など）を戻した
  - Lua：axr_main.script と dxml_core.script は smoke 版（GOYU の Quark DXML 変更は落ちた）、_g_patches.script は GOYU の Quark ssrs 高速化を足した
  - 関係キャッシュ（InvalidateAttitudeCache）は smoke で削除済みなので呼ばない
  - xrGame/xrEngine の vcxproj で重複したファイル（gunfire_tails、steam_audio_console、steam_audio_debug）を 1 つにした
  - 未確認：MSVC でのビルド（ここではコンパイルできない）、ゲーム内の動作すべて
- 2026-12-18：goyu-v078 に BloodEngine を最新へ。(1) 12/16 の 48dca0ca（Painter 11/25→12/15 の差分、GOYU 向けに調整済み）を cherry-pick。衝突 6 件：雨の波紋テクスチャ 2 件は smoke 版、ResourceManager.h は両方、ModelPool は Painter の debris キャッシュ＋smoke の PERF_SCOPE。BloodEngine の着弾音クリップ（SoundImpactClip、xrSound の loader/target 変更）は xrSound が smoke（Bodycam 0.4.1）版で構造が違うため取り込まない。(2) BloodEngine 2026121603（Painter V13 12/16、Main_SSS24 の patch）と 12/15 の差分を適用：SSS24「EX - Grass Instancing」と Atmospherics「Grass Instancing」用の描画（hw_Render_sss、StructuredBuffer の 48 バイト行、頂点シェーダーのリフレクションで detail_instancing を判定）。GOYU の r__grass_instancing とは別経路で、シェーダーが StructuredBuffer を読むときだけ使う。USE_DX11 の define は smoke が shader_compile_options でソースなしに作るので、shader_compile 側で足した。SSS24 の extra lights の影スロット修正は、smoke 版が既に範囲チェック済みなので smoke 版のまま。未確認：ビルド、ゲーム内の草
- 2026-12-18：goyu-v078 のビルド成功（Actions 50290272112、8回目）。直したビルドエラー：read_optional_blob を smoke の LocatorAPI（file + file_from_archive）で書き直し、light.h の bFireSource/bFireDetailed の重複、Level.cpp の prefetch_thread_done（Painter の prefetch スレッドは join で待つので削除）、hw_SssType に InstTwin の E を渡す、ShadowHoldXForm の return false、SkeletonCustom.h の runtime geometry メンバーの重複、shader_compile の skinning 引数（PainterBurnBridge、PainterParallelShaderLoad、PainterShaderMenu）、NormalizeSceneSsaoQuality の定義を r4_rendertarget.cpp に戻した。ゲーム内は未確認
- 2026-12-18：MO2（Squared Away）を smoke v0.7.8 のパックに合わせた：1 - Bodycam-GAMMA-Patch-2.1.1、2 - Bodycam-Grass-Optimisation-2.1.1、3/4/6 の v0.7.8 版、Patch アドオン 10 個（Oleh MovementSFX はユーザーの版の方が新しいので入れない）、REDONE South chair fix。G1 2.0.1 / G2 5.0.0 / 旧 3・4・6、GOYU 3DSS 5.03 x G1 Shader Merge、GOYU engine shader headers、Atmos RC8.2 / Wearable RC8.1+ / Anti-Lag アドオンは外した。元の modlist は modlist.txt.before_v078
- 2026-12-18：スポーンの分散（smoke v0.7.8 の方式を Painter の spawn stream に足した）。プレイ中は ProcessSpawnEvents が 4ms を超えたら打ち切り、残りをキューの先頭に戻して次のフレームへ（ロード画面中は一気に）。後回しにした物体の ID を deferred_spawn_ids に入れ、ProcessGameEvents はその物体あての M_EVENT を本体のスポーンまで待たせる（マージで落ちていた smoke の待たせる処理を戻した）。各イベントの可否は今まで通り Painter の Admit が決める。未確認
- 2026-12-18：r_dsgraph_render_water に保険。12/17 の5件のクラッシュ（l07_military / y04_pole、スコープを覗いた時、read 0x10、svp の phase_combine から）は、旧 GOYU エンジンがレベル読み込み後に作るスコープ用ターゲットで s_ssfx_water を作っていなかったため（作成行がコメント）。v0.7.8 はコンストラクタで b_loaded 時に作るので直っているはず。それでもシェーダーが空なら水を描かずに戻る
- 2026-12-19：ブランチ goyu-v079。smoke v0.7.9-dev（e6d1907c）を goyu-v078 にマージ。中身：静的ライトの影キャッシュ（r__light_shadow_cache、既定 0 = オフ、インストーラーは 384）、AI スケジューラーの別スレッド（mt_scheduler）、セーブ読み込みの寛容化（alife_save_object_guard.h など）、PiP スコープの雨・DOF・Reference のフレア、DX11 フレーム制限のスリープ化、UI テクスチャは常に全解像度。衝突は 3 か所でどれも両方残し：light.cpp の include（PainterFireLocalLights.h と xrRender_console.h）、r4.cpp と r4_loader.cpp のレベル終了処理（RuntimeShaderCache::Clear / PainterFire::Clear の後に light_shadow_cache_release）。Painter の煙中ライトの光の筋（painterAirBeams）は新しい影キャッシュのループ内にそのまま入った。ビルド成功（Actions 50424259013、1回目）。MO2 は 3 - DLSS-FSR3 Compat Patch の modxml_dlss_options.script と st_monolith_dlss.xml を v0.7.9 版に（Sharp scope lens の行）。Glossy の PiP 漂流物は Trohm の「Glossy Puddles Overhaul - PiP Scope Patch」で入っている。未確認：ゲーム内の動作すべて、mt_scheduler 1 と Painter の AI の組み合わせ
- 2026-12-19：はしごを降りると滑り落ちて死ぬ件。Bodycam V0.4（12/10）の移動物理 Host::LimitVelocity が標準の速度制限（下向きも含めた全体を歩行速度に抑える）を置き換え、落下は無制限にしていたため、はしごを降りる速さが抑えられず落ちて着地ダメージで死んでいた。はしごに付いている間（CElevatorState::Active、近く・登り降り・離れる途中）は LimitVelocity を標準に任せ、Tune と StepContact も同じ判定に。回避策は bodycam_movement_physics_enable 0。未確認
- 2026-12-19：PiP スコープを覗いて撃つと、g_firepos_zoom 0 でも弾が実際の銃口から出ていた（svp_weapon.cpp の ResolveRay が barrel_blocked でなければ muzzle を始点にする）。遮蔽の上から覗くと銃口側が遮蔽に隠れて弾が吸われた。FireposActive() が偽なら目の位置から、向きはゼロイン点へ。未確認
- 2026-12-21：HUD モデルに無いボーンを attachable_hud_item::set_bone_visible で表示切り替えしようとすると R_ASSERT で落ちていた（GOAT/OWC が scope_status 2 にした銃を、Chintsuujyou Armament の SCAR・Glock 19 Gen5 が別モデルに差し替え → `has no bone [wpn_scope]`）。セクションとボーンの組ごとに 1 回ログ（`! [GOYU] model [...] has no bone [...]`）して何もしないように。未確認
- 2026-12-21：NPC の銃声が壁越しでもこもらず大きい件（エンジン更新後から）。v0.7.7 の遮蔽スロットル（query_occlusion）は、鳴り始めの force 呼び出しでも予算（64〜128回/2ms）切れで断られると新しい emitter の初期値 1.0（遮蔽なし）のまま鳴らしていた。撃ち合いで予算が尽きると壁の向こうの発砲がそのまま聞こえる。鳴り始めは常にレイを撃つ（旧挙動）ように修正。あわせてマージで登録が消えていた snd_occlusion_update_ms（0 で毎回クエリの旧挙動）と snd_direct_stereo をコンソールに登録。未確認
- 2026-12-21：NPC の銃声が「耳元で鳴る」件の本命。gunfire_tails の屋内テイク（weapons\_shared\stereo\reflectors の reflector_int_N、ステレオ）は、屋内にいると NPC の tail レイヤーにも鳴らされていた。ステレオはエンジンが 2D（リスナー位置）にするので、どこで撃っても耳元で距離減衰なし。snd_npc_tails や Steam Audio をオフにしても snd_indoor_tails が 1 なら起きる。NPC は Steam Audio が世界に置ける時（sm_SteamAudioWorld）だけ屋内テイクを使い、それ以外は元のモノラル tail のまま鳴らすよう修正。当面の回避は snd_indoor_tails 0。未確認
- 2026-12-23：ブランチ goyu-v080。smoke v0.8.0-dev（51b9a3a4、v0.7.9 から 15 コミット）を goyu-v079（23184e94）にマージ。衝突 6 ファイル：SkeletonCustom.h / SkeletonX.cpp / WallmarksEngine.cpp / xrRender_console.cpp は両方残した（SkeletonX は GOYU の vBase を保つ）。GPU 血（r__gpu_blood_decals）は Painter の血と役割が重なるので GOYU では既定 0（modxml_gpu_blood_options.script の既定も 0。0 の時はショットガンの血の間引きも働かない）。script_game_object.cpp の set_bone_visible は Painter の判定と goyu_bone_hide_rebuild を保ち、物理シェルを作り直す所に本家の lua ハンドルの付け直しと骨の表示の復元を足した。スプラッシュは GOYU のまま。AMD DLSS 5（r_amd_dlss5_mode）は既定オフ。セーブ読み込みで wpn_svu_nimble などが消える v0.7.9 の不具合の修正（object_factory creatable）を含む。pip_scope_flare（レンズフレア）は本家で削除
- 2026-12-23：Beretta 1301 / USP45 Compact の弾が真下へ飛んでいた。カメラ相対の経路 CWeapon::RayTransformHud（Slop-Ray、HudItem.cpp の Ray）が銃身の軸への回転をしておらず、aimpos だけ有効になってボーンの Z 軸（この銃では真下）に撃っていた。回転を GoyuTurnOntoBarrel にまとめ、両方の経路で呼ぶ。設定項目は goyu_fire_axis に改名（古いエンジンは無視して画面中央に撃つ）
- 2026-12-23：`g_goyu_barrel_converge`（0/1、標準 1、HudItem.cpp の GoyuConvergeOnBarrel）を追加。g_firepos off では弾が目の位置から銃身と平行に飛び、レーザーの点から目と銃口の距離だけずれ続けていた。銃身の線を実際に飛ばして当たった点へ、目からの弾を向ける。腰撃ちだけで、覗くにつれて元の平行に戻す（サイトのゼロインを変えない）。aimpos が有効な武器だけ（aimpos=false で goyu_fire_axis の無い武器は従来どおり画面中央）。12/1 に取り消した g_goyu_laser_aim とは別物で、投影は Ray と同じ hud_frame_to_world_proj を使う。未確認
- 2026-12-25：Painter のモデル判定をゆるめた（PainterVoxelLive_impl.h の model_shape_mismatch / read_model_plan）。GFY Full Pack 2.0 のモデルは GFY 1.06 の頂点を減らした版（名前・ボーン 47 本・子メッシュの数と順番は同じ）で、プロファイルの SHA-256 と一致せず「fullbody_profile_hash_or_size」で全部弾かれていた。OGF だけハッシュが違うときは、ボーン数・子メッシュ数が同じで、子ごとに基準頂点（最大 128 点）の 70% 以上が 2cm 以内にあれば使う。ほかのファイルのハッシュ確認と、資産の識別子（1.06 のハッシュ。VXGEAR01 / surface_bindings が参照）は元のまま。2.0 の 20 体で確認：全部通り、最低 86%。別モデルとの組み合わせ 6 組は全部拒否。ログは `[painter_goyu] model=... other digest than its profile`。ゲーム内は未確認
- 2026-12-25：銃を弄ると別マップへ飛ぶ件の根本修正。(1) Lua の script_attachment:get_transform() が HUD 座標のまま、bone_transform() はワールド座標を返していた（Bodycam v0.4 の hud_frame 移植での食い違い）。GOAT の owc_world_twins が両方を掛け合わせ、付属品を原点からの距離だけ離れた所に置き、銃の境界球が数百 m になっていた。Lua 用に GetTransformWorld を足して get_transform を割り当てた（C++ 側の GetTransform は元のまま）。(2) CActor::Radius に足す武器の半径を 2m までにした（level changer の接触判定に使う）。ゲーム内は未確認
- 2026-12-25：本家 demonized（dev / dev-mt-render-oxr-port、12/25 時点）から衝突しない修正だけ cherry-pick。92563eb1（消える途中の敵を引き継ぐ時のクラッシュ）、652822e8（crow リストの排他。倒れた NPC が固まる件）、06142785（連射速度がフレームレートで遅くなる件）、05d4ec9f（登録済み物体の二重登録）、82ddea40（十字線の頂点数）。連射は GOYU で 1 フレームの持ち越しを 50ms までに制限（カクついた時にまとめて撃たないように。WeaponMagazined / WeaponSSRS の state_Fire）。c64cbfdc（SSS のライト枠）は修正済みだった。MT レンダラー（PR #976、83690aff）は 205 ファイル衝突のうえ開発中なので見送り
- 2026-12-25：屋外でプレイヤーの足音・装備音・リロードが部屋の反響に送られていた（ComputeFlat の body_send が屋内外で同じ）。屋内度（gunfire_tails.cpp の IndoorShare）で減らす。コンソール `snd_steam_audio_body_outdoor`（0〜1、標準 0.1）＝屋外で残す割合。snd_indoor_tails 0 でも効く。銃声は従来どおり
- 2026-12-25：NPC の持ち物に、上書き（![...]）だけで本体がないセクションがあると F_entity_Create の r_string("class") で落ちていた（lttz_ll_find_doctor の部隊、wpn_val_modern_ps01）。spawn_supplies で class がない物は飛ばし、「! [spawn_supplies] item ...」をログに出す
- 2026-12-28：Sw1zzy's Gear 1.1 の NPC モデル（actors\swgear*\gNNN_<頭>.ogf、5670 個）でも Painter の欠損が出るようにした（painter_voxel/BorrowedProfile.h、PainterVoxelLive_impl.h の borrowed_base / read_borrowed_plan / borrowed_rig_fits）。このモデルは GFY の体を着せ替えたもの（ボーン 47 本・バインドポーズ同じ、服のずれ 1cm 前後）なので、元の GFY モデルのプロファイルから体内・切断面・物理を借り、表面（source_geometry / shading / children / bindings / coat_roots / accessory）は読み込み時にモデルから作る。対応表は `painter_borrowed_profiles.ltx` の [sw1zzy_gear]（gNNN = 元モデル。MO2 側に置く。無ければ従来どおり）。identity はモデル自身の SHA-256（物理・ボーンの blob の先頭のハッシュも書き換える）。分離用の blob はファイルでなくメモリで渡す（AssetFile::data）。貫通の出口は元モデルの外形で決まるので、borrowed_surface のときだけ 3cm 以内の表面を出口にする。体に合わない（5cm 以内が 6 割未満）、バインドポーズが違うものは使わず `! [painter_goyu] model=... borrowed profile refused` をログに出す。Linux で LiveDamageWorker をコンパイルして 5 体型・6 モデル（足・腕・頭・太もも）の切断を元モデルと比べて確認。ゲーム内は未確認
- 2026-12-30（午後）：NPC の着替え（set_visual_name、Sw1zzy's Gear）でネイティブ例外 → 主人公の Lua バインダーが外れて BusyHands、の対策。`goyu_fault_guard.h`：アクセス違反だけを捕まえて `! [GOYU fault]` に手順名・NPC・モデル・`exe+0x..`（同じビルドの pdb で行が分かる）を出す。CAI_Stalker::ChangeVisual は手順ごとに包み、1つ落ちても残りを新しいモデルに結び直す。CStalkerAnimationDataStorage は「最初に見たモデルのポインター」ではなくモーション一式を鍵に持つ（消えたモデルを読む可能性をなくした）。落ちた手順は未特定、ログ待ち
- 2026-12-30：ブランチ goyu-v081。本家 demonized の main（リリース 2026.12.26、5bfd2f82）を取り込んだ。共通の土台は 12/7（a5b7ae2a）、本家側 212 コミット。丸ごとのマージは 98 ファイル・約 300 か所の衝突（SSS24 と草のインスタンシングを両側が別々に移植）なので、コミット単位で cherry-pick し、最後に `merge -s ours` で「ここまで見た」と記録した。次回は `git log goyu-v081..demonized/main` で新しい分だけ出る
  - 追記：テクスチャ枠 128 と `shader_bus.pass_slots()`（b624319f）も入れた。解像度変更の修正（f10412e7）は外した：本家の SSS24 アップスケーラー用の `Device.Target_Width` を使うもので、GOYU には無い（1回目のビルド 52636826634 はこれで失敗）。`print_ik_warnings` の実体は ik_anim_state.cpp だけにした
  - 入れた：スポーン・スマートカバー・パトロールの修正、モーションの排他、パーティクル更新の待ち合わせ、モデルの骨計算の排他（issue 468）、武器のメモリリーク、散弾銃（g_shotgun_finish_shell_on_cancel、詰まり解除アニメ）、スクリプト雷（weather.thunderbolt）、カメラ衝突の新方式（g_actor_camera_collision_mode、標準 0 = 従来）、r3_depth_clip、PDA 明るさ、HUD の IK 許容（hud_ik_tolerance）、shell_scale、[BusyHandsDebug] のログ、キー名の文字コード など
  - 入れない：SSS24・草のインスタンシング（GOYU/smoke のものを使う）、DX8〜10、CI、テクスチャ読み込みとモデルプールとメモリ統計とスクリーンショットの待ち行列（GOYU に別の実装がある）、体の弾痕・血（Painter）、CPU アフィニティ（本家でも標準オフ）、9ecf15ae（局所ライトの草の影を ssfx_grass_shadows 1 から出す。重くなる）、c9545f8a（NPC スポーン時の HUD モデル読み込み対策の取り消し。GOYU は対策を残す）、shared_str の並べ替え（8f30e73a）
  - 本家 dev の 12/26 以降（リリース前）は入れていない
  - NextRay Engine（CnRJay）は基準にしない：1.0 は DX11 のみで FG なし、Painter/Bodycam なし、差が約 32 万行。良い修正を拾う先

- 2027-01-02：ガスマスク越しの音。コンソールに `snd_helmet`（0〜1、標準 0 = 何も変わらない）と `snd_helmet_volume`（0〜4、標準 1）を追加。どちらも user.ltx に保存しない（MOD のスクリプトがマスクの着脱で切り替えるため。CCC_FloatNotSaved）
  - 音色は IMSC by SELEVON のヘルメットフィルター（4 バンド EQ × 6 段）と同じ曲線。IMSC は OpenAL のエフェクトスロットで作っているが、ここでは Steam Audio のミックスに届かないので、サンプルに直接かける（xrSound/SoundHelmet.h）。Steam Audio のミックス全体（steam_audio_mixer.cpp）と、OpenAL が直接鳴らす音（SoundRender_TargetA::fill_block）の 2 か所
  - 音量は IMSC の -9.6 dB ではなく -20 dB。元のままだとマスクなしより 5〜12 dB 大きくなり、足音が割れる
  - 音楽（st_Music）とイントロにはかけない。切り替えは 0.3 秒のフェード。OpenAL が直接鳴らす 2D のループ音（環境音）だけは先に最大 1.2 秒ぶん読み込んであるので、切り替わりが約 1 秒遅れる
  - 未確認：ゲーム内の聞こえ方
- 2027-01-02：読み込み開始時のクラッシュ（`bus_passes_update` → `~pass_spec`、2027-01-01 23:15 と 01-02 16:52）。`CSheduler::internal_Register` が、登録後すぐ消えた物の `shedule.b_RT` に書き込み、そのメモリを使い回した `bus_runs` の `inputs` のポインタが 0x10000000 だけずれていた。`b_RT` は `Register()` で設定済みなので、後からの書き込みをやめた。ゲームでは未確認
