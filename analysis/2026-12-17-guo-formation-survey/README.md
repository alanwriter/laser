# 郭振華老師的編隊控制研究與三車專案的交集

查核日為 2026-12-17。以臺大工程科學及海洋工程學系郭振華教授、其水下載具實驗室與合作團隊為範圍，選錄與編隊、相對感知和協同觀測有關的工作。

**最值得借用的研究問題是「什麼位置取得的觀測，足以讓隊伍採取下一步行動？」** 郭老師團隊研究過跟隨者在哪些相對位置能可靠估計前車，也研究過如何讓三艘船根據共同觀測移動。三車可把這兩個問題接起來，測試 Follower 的局部觀測能否幫助 Leader 選車、確認和改派。

## 先按研究問題選讀

| 你的問題 | 先讀哪篇 | 閱讀時要找的證據 |
|---|---|---|
| 彎道中，Follower 應追哪一個參考點？ | 下列第 2、3 篇碩論 | 圓心、半徑、相位差、各船參考軌跡如何定義？誤差變大時改參考還是改控制輸出？ |
| 收到過時的 Leader 資料怎麼辦？ | 第 1 篇碩論 | 哪個訊號延遲？固定或時變？跟隨者需要哪些時間戳與模型？比較基準是什麼？ |
| Follower 裝便宜相機，能多做什麼？ | Yen 等人的機器魚定位、Guo 的量測方向選擇 | 哪些相對位置會讓量測不足？怎麼用外部參考驗證？ |
| 有任務時，整隊如何行動？ | Hou 等人的三船追蹤模擬 | 觀測結果如何更新隊形目標？隊形誤差和任務誤差能否分開評量？ |

## 人物、計畫與研究脈絡

[臺大工學院 115 學年度主管名冊](https://www.eng.ntu.edu.tw/sub/eng/newsletter/2026/309/News_Photo_Content_n_63049_s_264753.html)可核對船舶及海洋技術研究中心主任身分。[工科海洋系師資頁](https://homepage.ntu.edu.tw/~ntuesoe/tw/faculty.html)列出機器人學、水下載具、船舶運動控制、智慧航運與海洋綠能。[教師資料](https://homepage.ntu.edu.tw/~ntuesoe/tw/001/Upload/1040/ckfile/7350cc9d-32ff-4529-aa8f-cb670bf53aae.pdf)另列無人海洋載具編隊控制，署名可見 Jenhwa Guo、Jen-Hwa Guo、J. Guo。

- [水下載具實驗室研究簡報，第 3–4 頁](https://homepage.ntu.edu.tw/~ntuesoe/tw/001/Upload/1040/ckfile/95344349-4bf5-4af7-ac2b-292621c469cf.pdf#page=3)將機器魚群游研究追溯到 2009 年，另列 2020–2022 年「無人海洋載具群隊之海洋移動觀測系統」，科技部計畫 **MOST 109-2221-E-002-197-MY2**。
- [臺大理學院聲層析海洋測繪介紹](https://www.science.ntu.edu.tw/fiveyears/newsletter47/08.Ocean-Huang.pdf)記載黃千芬教授主持的跨院合作，郭老師實驗室參與三艘無人水面載具建置。團隊發展回饋控制器，同時處理隊形與軌跡追蹤，讓船隊依規劃路徑蒐集資料。這能支持「三船平台與控制開發」的描述，個別海試仍要查實驗配置。
- 使用者提供的《基於分散式聲學感測之多載具非線性預測控制與時延補償協同策略》可列為**申請題名**。本次公開檢索未確認核定編號、執行年度、摘要或同名論文。光看題目無法判定聲學感測硬體、延遲來源與控制器形式，也無法把下列碩論歸為此案成果。

## 指導碩論的五條線索

依[臺大 Labook 郭振華指導論文索引](https://tw-labook.pages.dev/ntu/p/%E9%83%AD%E6%8C%AF%E8%8F%AF/)的題名、學年度、關鍵字整理。下列題名連到索引所列的臺大原始典藏。查核時典藏頁拒絕連線，未能核對作者、全文、實驗數據及學位授予日期。第 2 篇在索引的提交日期與學年度不一致，故統一按學年度列示。正式引用前應再看扉頁及摘要。

1. **114 學年度，索引提交日 2026-08-18**　[網路通訊延遲下無人水面載具領導者–追隨者編隊之預估控制研究](https://tdr.lib.ntu.edu.tw/jspui/handle/123456789/104161)。最直接的 Leader–Follower 對照。英文題名使用 *Predictor-based*，不足以認定採用非線性模型預測控制（NMPC）。
2. **110 學年度**　[自主式水面載具使用軌跡重規劃即時修正圓形編隊控制軌跡誤差之研究](https://tdr.lib.ntu.edu.tw/jspui/handle/123456789/83353)。最適合對照轉彎時的參考軌跡生成。要區分「依誤差重規劃」與本專案「從歷史位姿重建路徑」。
3. **110 學年度**　[自主式水面船隊圓形勢場法編隊及其應用於海洋聲層析之研究](https://tdr.lib.ntu.edu.tw/jspui/handle/123456789/85796)。可與成大陳秉輿 2025 年碩論的人工勢場、結構吸引力與模糊調參並讀。先比較各自要保持的幾何關係。
4. **109 學年度**　[海洋聲層析之自主式水面載具編隊控制研究](https://tdr.lib.ntu.edu.tw/jspui/handle/123456789/16301)。關鍵字含欠驅動載具、動力模型與反步控制，適合先查系統如何分層，再評估哪些假設適用於差速車。
5. **108 學年度**　[利用尾隨載具的側線壓力陣列於被動式前導機器魚定位之研究](https://tdr.lib.ntu.edu.tw/jspui/handle/123456789/21172)。可搭配下方有公開摘要及水槽驗證的定位期刊論文。

## 郭老師具名的論文與會議成果

### 編隊與感知

- **2023，海洋科學年會摘要，印刷頁 54**　Hou, Huang, Guo & Zheng，[Simulation study of vortex tracking in the strong wake behind Green Island using an ASV fleet](https://www.osroc.org.tw/files/2023%E5%B9%B4%E6%B5%B7%E6%B4%8B%E5%B9%B4%E6%9C%83%E8%AD%B0%E7%A8%8B%E8%A1%A8%E8%88%87%E6%91%98%E8%A6%81%E9%9B%86.pdf#page=57)。三艘自主水面船共同估測流場，讓隊形中心追蹤估出的渦旋中心。模擬中以隊形中心和真實渦心的均方根距離相對於隊形半徑評量。這給了任務績效的例子，摘要未描述單船離隊、改派或歸隊。
- **2023，IEEE UT 會議**　Qing-Da Chen 等人與 Guo，[Vector Field-Based Guidance Method for Collision Avoidance of Unmanned Surface Vehicles](https://doi.org/10.1109/UT49729.2023.10103444)。[大會名單 SP09](https://ut23.org/download/ut23-student-poster-ver2.pdf)可核對作者。作為未來離隊、歸隊時的避碰延伸閱讀，本次只核對書目。
- **2020 年上線，卷 16 第 1 期，016007**　Yen, Huang, Chang & Guo，[Localization of a leading robotic fish using a pressure sensor array on its following vehicle](https://doi.org/10.1088/1748-3190/abb0cc)。跟隨者利用局部水壓反推前導者位置。正前、左前及右前方的估計較可靠，正側方較差。研究用水槽試驗檢驗估測與回饋控制，另以雷射掃描比對位置。[論文摘要](https://pubmed.ncbi.nlm.nih.gov/33252052/)與[臺大中文圖解](https://www.oc.ntu.edu.tw/researchreports/21269/)可一起看。相機需要自己的角度與遮擋實驗，不能沿用壓力陣列的有效角度。
- **2018，Ocean Engineering**　Yen & Guo，[Phase controller for a robotic fish to follow an oscillating source](https://doi.org/10.1016/j.oceaneng.2018.04.082)。利用局部壓力量測控制魚尾與外部振盪源的相位差。跟隨的是週期運動，與跟隨車的平面位置誤差不同。
- **2008，Ocean Engineering**　Guo，[Optimal measurement strategies for target tracking by a biomimetic underwater vehicle](https://doi.org/10.1016/j.oceaneng.2008.01.007)。單一仿生載具用低成本測深儀選擇量測方向，兼顧狀態估測與觀測成本。可啟發「哪個視角提供較有用的證據」，沒有直接比較多車派遣。

### 聲學觀測背景

- **2025，JASA 會議摘要**　Huang, Chen & Guo，[Time-reversal acoustic tomography for coastal current monitoring](https://doi.org/10.1121/10.0040879)。在八尺門進行固定與移動測站試驗。聲波傳播時間差用於估測海流，和控制封包的網路延遲是不同量。
- **2023，Journal of Atmospheric and Oceanic Technology**　Chen 等人與 Guo，[Optimum Estimation of Coastal Currents Using Moving Vehicles](https://doi.org/10.1175/JTECH-D-23-0039.1)。比較流場重建方法，以獨立流速量測驗證。[臺大典藏摘要](https://scholars.lib.ntu.edu.tw/entities/publication/ac59fcc4-05f8-4256-b083-1c4e0f5022a5)
- **2020，JASA**　Chen 等人與 Guo，[Mapping coastal circulations using moving vehicle acoustic tomography](https://doi.org/10.1121/10.0002031)。[臺大海研所說明](https://www.oc.ntu.edu.tw/researchreports/21151/)記載望海巷試驗使用自主水下載具、漁船和錨碇浮標，引用時應保留三種平台的差異。

## 回到三車專案

依據[論文資料索引](../../docs/THESIS_MATERIALS.md)所列的 8/26、9/7 簡報和陳秉輿碩論、11/24 會議與 12/17 架構討論、[研究路線](../../docs/ROADMAP.md)及 [GitHub #11](https://github.com/alanwriter/laser/issues/11)，可把工作拆成三個能各自驗證的問題。以下是本次建議，尚未定案。

### 1. 編隊比較要固定什麼？

[Follower 程式](../../pi_rover/follower_formation.py)的 `FormationTracker` 將偏移量依 Leader 當下航向旋轉，`PathFormationTracker` 依沿路徑進度與車道切線追蹤。要回答老師提的兩種控制器比較，應先定義雙方共用的隊形要求，固定起點、路線與速度，再看進彎、穩定轉彎、出彎的橫向、前後和航向誤差，另記轉向平順度、最小車身間隙及中止次數。若兩法的目標幾何不同，各自追蹤誤差需和共同任務指標分開報告。

11/18 的 D 與 11/24 的 D′ 比的是[同一控制律的兩種路徑來源](../2026-11-24-breadcrumb-path/README.md)。兩趟都是 38 mm/s，各一趟。以下依各車 CSV 中事件以 `control_` 開頭的列重算。橫向誤差相對於各自的參考，均為車上里程估計。

| 路徑來源 | F1 / F2 橫向 RMS（mm） | F1 / F2 收包後經過時間中位數（ms） |
|---|---|---|
| [D 解析路徑](../2026-11-18-left-turn-site/real_run_123302Z/) | 11.4 / 10.3 | 20.75 / 20.70 |
| [D′ 軌跡重建](../2026-11-24-breadcrumb-path/real_run_084014Z/) | 7.0 / 16.3 | 22.72 / 21.95 |

兩車變化方向相反，尚無法宣稱某法較優。若要驗證地面間隙，需另有標定過的外部量測。[已知問題](../../docs/KNOWN_ISSUES.md)記錄了車上估距與影片不一致的情況。

### 2. 現有資料能支持時延補償的論點嗎？

[舊分析](../2026-11-24-turn-controller-errors/README.md)表中「Leader 封包延遲」容易誤讀。查核 `7d1ea22` 的 `receive_latest()` 和 `FollowerCsvLogger.record()` 後，D、D′ 共 2,391 筆控制紀錄都符合下式。

```text
leader_frame_age_s = monotonic_s - leader_received_monotonic_s
```

兩個時間都取自同一台 Follower，分別在寫紀錄時與程式讀取 UDP 封包後取得。這個時間差排除了送端到收端讀取前的傳輸過程。因此，**現有欄位無法證明網路延遲可忽略，也無法把 13–16 秒的擺動歸因於網路。**

若要延伸，先用離線回放施加已知延遲，固定路徑來源，比較無補償和簡單外推的結果。回放只能看參考與指令如何改變，要評估車體追蹤誤差需有閉迴路模擬或獨立實測。實測時以封包序號對應取樣、傳送、接收與控制時刻，另校驗各車時鐘偏差。輪速對命令的反應延遲也應獨立量測。

### 3. 低成本視角能否改善分派？

[12/17 離線示範](../2026-12-17-observation-demo/README.md)只在 Mac 用合成影像跑通 F2 先獲派、回報方塊、改派 F1、確認綠色 X 的流程。實車的影像傳輸、跨車逾時、指向及歸隊仍待驗證。

建議先用相同靜態照片組，依照遮擋時點與視角分組。每組都比較三個版本，保持確認規則、每次等待時間和總截止時間一致。

| 版本 | 首次選車 | 失敗時 | 要回答的問題 |
|---|---|---|---|
| A | 與影像無關，事先平衡 F1、F2 先派次數 | 結束 | 沒有局部回報時的基準 |
| B | 依 Follower 綠色區域比例排序 | 結束 | B 對 A 檢驗局部資訊是否改善首次成功率 |
| C | 同 B | 改派另一台符合條件的車一次 | C 對 B 檢驗多一次機會的收益與時間成本 |

用人工標註區分真正的 X、綠色干擾物和完全遮擋，保留兩車都看不到的例子。分開報告首次成功率、截止前完成率、錯誤確認率與改派耗時。若要證明「依觀測排序」在允許重試時仍有價值，再補 A 也能改派的版本。離線以判定結果為主，跨車才量端到端時間，待有實際移動再加歸隊時間與隊形恢復誤差。

## 如何查台灣學者

1. 到[國科會研究人才查詢](https://arspb.nstc.gov.tw/NSCWebFront/modules/talentSearch/talentSearch.do?LANG=chi&action=initSearchList)與系所網站查人名、英文署名、學校和研究室。用臺大工科海洋系、Yen 或 Huang 等共同作者排除同名。
2. 到[政府研究資訊系統 GRB](https://www.grb.gov.tw/search)選研究人員查詢，以「郭振華」找人，分別查主持、共同主持。回研究計畫查詢，用「無人海洋載具」「群隊」「聲層析」「時延補償」分次查，或試計畫編號。保存核定編號、年度、角色與成果報告連結。
3. 到[國圖臺灣博碩士論文知識加值系統](https://ndltd.ncl.edu.tw/)把欄位設成「指導教授」，輸入「郭振華」，限「國立臺灣大學」。搭配「編隊」「追隨者」「預估器」「軌跡重規劃」「群游」「觀測度」逐個查。用臺大典藏核對作者、口試或出版年、摘要、永久網址與全文開放狀態。
4. 用[臺大學術典藏](https://scholars.lib.ntu.edu.tw/)和 [Google Scholar](https://scholar.google.com/) 補期刊及英文會議。建議分次搜尋 `"Jenhwa Guo" "robotic fish" Yen`、`"Jen-Hwa Guo" "acoustic tomography"`、`"Jenhwa Guo" "ASV fleet"`。找到相關碩論後，加上學生英文姓名搜尋後續投稿。最後回出版社或 DOI 查作者，防止把引用郭老師的文章算成他的著作。
5. 中文研討會可以查[中華民國海洋學會](https://www.osroc.org.tw/OSROC/)的年會摘要集。下載後同時搜中英文人名、合作者與專題名稱，並記下印刷頁碼。會議摘要、學位論文與期刊文在文獻表應分開標示。
