# CLAUDE.md — SSS24 + Squared Away + DLSS FG エンジン

S.T.A.L.K.E.R. Anomaly + GAMMA 向けの自前エンジン（SSS24 ベース）の作業メモ。
前の FG エンジン（`sa-fg-v04-bc031`、Fomok ベース + Bodycam PiP）の経緯は、そのブランチの CLAUDE.md を参照。

## ブランチ構成（2026-12-14 作成）

| ブランチ | 中身 |
|---|---|
| `sss24-base` | 上流 `all-in-one-vs2022-wpo-mt`（Demonized 2026.11.27 MT, 707ca7680）+ SSS 24 公式ソース（zip の `Mr.Demonized 2026.11.27 - MT.diff` と src/Layers/xrRenderPC_R4 の 5 ファイル、Streamline 2.11.1 / FidelityFX FSR3 SDK） |
| `sss24-sa` | `sss24-base` + Squared Away（`amp-hooks-mt`）のマージ |
| `sss24-fg` | `sss24-sa` + DLSS フレーム生成（このブランチ。ユーザーが使う本命） |

- ビルド：`.github/workflows/sss24-build.yml`（上の 3 ブランチへの push で自動。DX11 / DX11-AVX のみ）
- 成果物 `<ブランチ名>-DX11`：`bin/AnomalyDX11*.exe`、`bin/streamline/`（DLSS-G/Reflex の署名付き DLL）、`bin/nvngx_dlss.dll`（310.9.1）、`db/mods/00_modded_exes_gamedata.db0`
- 作業環境からは成果物をダウンロードできない（blob ホストがプロキシで拒否される）。ユーザーに Actions のページから取ってもらう
- ドキュメントだけの変更は、コミットメッセージに `[skip ci]` を付けてビルドを回さない

## SSS24 ソースの取り込みで分かったこと

- SSS24 の「フルソース」は zip の `MANUAL INSTALLATION - MODDED EXE/src ( Developers only )/` にある `.diff` 2 つ（通常版と MT 版）。src フォルダの 5 ファイルだけではない
- MT 版の diff は上流 `all-in-one-vs2022-wpo-mt` の 11/27 時点に 72/72 ファイル一致で当たる
- Streamline SDK 内の `.gitattributes` が LFS 指定になっていて、公開フォークには新しい LFS オブジェクトを push できない → SDK の `.gitattributes` を消し、`sl.interposer.lib` は通常ファイルで保存、不要な PDF と vswhere.exe は除外
- Bodycam（asuparabekon/xray-monolith-bodycam）は上流を squash で取り込んでいるため git merge 不可（共通祖先が 7 月扱い）、かつレンダラーが SSS24 のポストプロセス再構成と正面衝突する → 今回は見送り。作者の SSS24 対応待ち

## DLSS FG の移植（`sss24-fg`）

- Streamline はプロセスに 1 つしか持てない。SSS24 は D3D11 で Streamline を静的リンク（DLSS SR + Reflex + PCL）、FG は D3D12 の presentation bridge 上の Streamline（DLSS-G + Reflex + PCL）
- → SSS24 側の Streamline をやめ、**DLSS SR は NGX 直呼び**に置き換えた（`NgxSuperResolution.cpp`、インターフェースは SSS24 の `SLWrapper` のまま）。`sl.interposer.lib` のリンクも外した
- Reflex/PCL は bridge 側。`ssfx_reflex` の値は `personal_fg::BeginSimulation` で bridge に渡す（FG 中は最低でも Low Latency）
- FG の入力
  - 深度とモーションベクター：アップスケール直後（`r4_rendertarget_phase_combine.cpp`、DLSS/FSR の switch の直後）。深度は `rt_tempzb`（表示解像度のテクスチャで、左上にレンダー解像度分の有効領域）、MV は `rt_ssfx_motion_vectors`（レンダー解像度）
  - bridge 側で「深度は MV 以上のサイズで可、レンダー解像度は MV のサイズ」に変更済み
  - HUD なし画面：`CRender::Render()` の `phase_combine()` 直後（2D UI 描画前）
- ジッター：SSS24 の `Device.HaltonJittering`（ピクセル単位）を (x, -y) で DLSS SR と FG の両方に渡す（SSS24 の Streamline 版と同じ符号）
- コンソール：`r_dlss_fg on/off`（既定 off）。条件は DLSS か FSR のアップスケール（`ssfx_upscaler`）が有効、MSAA off
- 停止条件：メニュー・ロード・ポーズ、暗視・熱視、スコープをのぞいている間（3DSS のレンズ／旧 SVP／2D フェイクスコープ）
- 失敗時は `-dxgi_old` 起動でネイティブ DX11 に戻る（bridge を作らない）
- DLSS 4.5 は `ssfx_dlss_preset preset_m`（または `preset_l`）。DLL は 310.9.1 を同梱

## 未確認・次の作業

- [ ] ゲーム内確認（ユーザー）：起動、`r_dlss_fg on`、ログの `[Personal FG]` / `[DLSS FG]` / `[DLSS SR]`、FPS、UI のちらつき、スコープ
- [ ] FG の ON/OFF を MCM に出す（SSS24 の MCM スクリプト側の作業）
- [ ] Bodycam PiP：作者が SSS24 対応したら再検討
- [ ] ATMOS の更新が来たら、SSS24 のシェーダーとの組み合わせを確認

## 進め方の決定事項

- ユーザーへの返答は日本語
- エンジンを変えたら、フォークに push して Actions でビルドし、ユーザーがゲーム内で確認する
- ユーザーが寝ている・仕事中の間は、無難な方を選んで進め、結果をまとめて報告する
