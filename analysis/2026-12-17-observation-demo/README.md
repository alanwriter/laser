# 三車靜態觀察任務｜Mac 離線示範

本次只驗證 [Issue #11](https://github.com/alanwriter/laser/issues/11) 的分派、確認與改派流程。三個角色都在 Mac 同一程序內。任務成功的條件是 Leader 在指派後收到的照片中驗出綠色 X。程式不開相機、網路、序列埠或 GPIO，沒有移動、歸隊或雷射指向。

## 從專案根目錄重跑

```bash
.venv/bin/python mission_demo.py
.venv/bin/python -m unittest -v test_mission_demo
```

預設以合成影像重現以下情境。

1. Leader 用既有 `vision_pointer.find_green_x` 找候選區，再用 5 × 5 網格檢查對角線和四邊空隙。
2. F1、F2 只回報最大綠色輪廓占畫面的比例。本次 F1 為 1.49%，F2 為 2.42%。Leader 先派比例較大者，同分時依輸入順序，無候選者不派。
3. F2 的確認照只有綠色方塊。Leader 退回後改派 F1，F1 的新照片有 X，結果為 `DONE`。每車最多派一次。
4. Leader 一開始看不到 X 時回傳 `NO_TARGET`。沒有可派車輛或全部驗證失敗時回傳 `FAILED`。

## 改用自己的照片

在本機 `recordings/observation/` 放入同一固定標記、相近解析度的 JPEG。先拍 Leader、F1、F2 三個視角，再從兩個 Follower 視角各拍一張作為收到指派後的回報。可在第二次遮住其中一個視角。

| 檔名 | 用途 |
| --- | --- |
| `leader.jpg` | 發現標記 |
| `f1.jpg`、`f2.jpg` | 局部觀察回報 |
| `f1_after.jpg`、`f2_after.jpg` | 只在該車獲派時才讀取的確認照 |

```bash
.venv/bin/python mission_demo.py --photos recordings/observation
```

## 驗證範圍

- 7 項任務測試通過，涵蓋無目標、無候選、單車可見、首次成功、錯誤形狀、缺少回覆與兩車都失敗。另用合成 JPEG 測過照片重播。缺少回覆以函式回傳空值模擬，檔案讀取失敗則報錯。
- 8/26 簡報內的既有標註截圖 `ppt/media/image23.png` 通過 X 形檢查，僅作單張相容性檢查。沒有獨立的三車影像資料。原簡報與影像不進 Git。
- 面積只作為排序依據。綠色雜物、視角和解析度會影響結果。形狀檢查是假設標記接近正向的簡易規則，無法證明照片的新鮮度或目標身分。
- 本機耗時僅涵蓋程式處理。跨車驗證時另記任務建立、指派、退回、改派和確認的時間，再計算完成率、完成時間和改派時間。
