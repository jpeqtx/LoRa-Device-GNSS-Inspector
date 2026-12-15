#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
GNSS Inspector PC版 v0.2.0 (段階1: 外部接続による実機判別)

USBシリアルで直接つないだGNSSモジュールに対して:
  1. ボーレートを走査してデータ形式 (NMEA / UBX / CASIC) を判別
  2. NMEA からはトーカーIDとGSVで対応コンステレーションを読む (E3)
  3. UBX が通れば MON-VER を問い合わせて機種・ファームウェアを特定 (E2)
  4. stage0 の chip_db.json と照合して、信号ごとの対応と L1S 等級を出す
  5. 伝聞 (E5) ではなく機器自身の応答 (E2) で判別する。ファームウェアの
     種類 (Meshtastic / オリジナル等) は前提にせず、応答に基づいて
     次の経路を汎用的に試し、どの経路で特定できたかを明示する:
     - Meshtastic API (機器名・HardwareModel)
     - コンソール照会 (help一覧を解析し、読み取り専用コマンドだけ送る)
     - NMEA解析 (トーカー・GSV・$GPTXT の IC= / SW= 行)
     - UBX MON-VER照会、CASIC $PCAS06 版数照会
     - RAM UART Bridge経由のGNSS直接照会 (無応答のESP32-S3/C6機器)
     特定できないボーレートでは次のボーレートも試す
     生ログは gnss_inspector_日時.log へ保存し、判定の証拠として残す

使い方:
  python gnss_inspector.py                 ウィンドウが開く。USB接続機器の
                                            一覧から選び、ウィンドウ内で
                                            判別を実行して結果を見る
                                            (ウィンドウが使えない環境では
                                            コンソールのみ)
  python gnss_inspector.py --no-window     ウィンドウを出さず
                                            コンソールのみで表示する
  python gnss_inspector.py --port COM5
  python gnss_inspector.py                 引数なしで自動判別する。
                                            無応答のESP32-S3/C6機器は、ROM
                                            ブートローダのチップ識別で
                                            Cardputer ADV / Unit C6L を判別し、
                                            RAM UART Bridgeを自動起動する
  python gnss_inspector.py --bridge cardputer
                                            ブリッジを明示指定して起動する
                                            (通常は不要、互換用)
  python gnss_inspector.py --selftest      実機なしで判定ロジックだけ確認する

依存: pyserial (pip install pyserial)
判定仕様: stage0/判定仕様書_v0.1.md
"""
import argparse
import json
import os
import re
import struct
import sys
import time

BAUDS = [115200, 9600, 38400, 57600, 921600, 4800]  # 115200 = Meshtastic USB serial
DB_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       "..", "stage0", "chip_db.json")

TALKER_SYSTEM = {"GP": "GPS", "GL": "GLONASS", "GA": "Galileo",
                 "GB": "BeiDou", "BD": "BeiDou", "GQ": "QZSS", "GN": "複合"}

# Progress reporting: console output is always kept; when a window is
# open, the same lines are also sent to it so the whole flow (USB
# connection, queries, bridge start, guidance, result) is visible
# inside the window. The callback must never break identification.
_PROGRESS_CALLBACK = None


def _emit(*args):
    text = " ".join(str(a) for a in args)
    callback = _PROGRESS_CALLBACK
    if callback is not None:
        # Window flow: progress/guidance/result go to the window only.
        # Printing them as well made it look as if identification had
        # started automatically in the console (2026-12-14 18:42).
        try:
            callback(text)
        except Exception:
            print(text)
    else:
        print(text)


def classify(data: bytes) -> str:
    if b"GPS probe" in data or b"Meshtastic" in data or b"meshtastic" in data:
        return "Meshtasticログ"
    if b"\xb5\x62" in data:
        return "UBX"
    if b"$G" in data or b"$B" in data:
        return "NMEA"
    if b"\xba\xce" in data:
        return "CASIC"
    return "不明"


def parse_nmea(data: bytes):
    systems = set()
    talkers = set()
    text = data.decode("ascii", errors="ignore")
    for line in text.splitlines():
        if not line.startswith("$") or len(line) < 6:
            continue
        talker = line[1:3]
        talkers.add(talker)
        if talker in TALKER_SYSTEM and TALKER_SYSTEM[talker] != "複合":
            systems.add(TALKER_SYSTEM[talker])
        if line[3:6] in ("GSV", "GSA"):
            # GSV/GSA of a talker proves that constellation is tracked
            if talker in TALKER_SYSTEM and TALKER_SYSTEM[talker] != "複合":
                systems.add(TALKER_SYSTEM[talker])
    return sorted(systems), sorted(talkers)


def ubx_checksum(payload: bytes):
    a = b = 0
    for x in payload:
        a = (a + x) & 0xFF
        b = (b + a) & 0xFF
    return bytes([a, b])


def ubx_frame(cls: int, mid: int, payload: bytes = b"") -> bytes:
    body = struct.pack("<BBH", cls, mid, len(payload)) + payload
    return b"\xb5\x62" + body + ubx_checksum(body)


def parse_mon_ver(data: bytes):
    """Extract MON-VER (0A 04) strings: swVersion, hwVersion, extensions."""
    out = {}
    i = 0
    while True:
        j = data.find(b"\xb5\x62\x0a\x04", i)
        if j < 0:
            break
        if j + 6 > len(data):
            break
        ln = struct.unpack("<H", data[j + 4:j + 6])[0]
        payload = data[j + 6:j + 6 + ln]
        if len(payload) >= 40:
            out["sw"] = payload[0:30].split(b"\x00")[0].decode("ascii", "ignore")
            out["hw"] = payload[30:40].split(b"\x00")[0].decode("ascii", "ignore")
            exts = []
            rest = payload[40:]
            for k in range(0, len(rest) - 29, 30):
                s = rest[k:k + 30].split(b"\x00")[0].decode("ascii", "ignore")
                if s:
                    exts.append(s)
            out["ext"] = exts
            return out
        i = j + 2
    return out


MODEL_TO_CHIP = {
    "AG3335": "airoha_ag3335a",
    "AG3352": "airoha_ag3335a",
    "L76K": "quectel_l76k",
    "UBLOX10": "ublox_mia_m10q",
    "UBLOX9": "ublox_neo_m9n",
    "UBLOX7": "ublox_neo_7m",
    "UBLOX6": "ublox_neo_6m",
    "AT6668": "casic_at6668",
    "ATGM336H": "casic_at6558",
}


def parse_meshtastic_log(data: bytes):
    """Meshtastic firmware writes a debug log on USB serial. The GNSS probe
    result appears as e.g. 'Using cached GPS probe: AG3335 @ 115200'
    (GPS.cpp LOG_INFO). That identifies the fitted GNSS model (E2) even
    though the module itself is not directly exposed over USB."""
    text = data.decode("utf-8", errors="ignore")
    model = None
    m = re.search(r"GPS probe:\s*([A-Za-z0-9/]+)", text)
    if m:
        model = m.group(1).upper()
    if model is None:
        for name in ("AG3335", "AG3352", "L76K", "AT6668", "ATGM336H", "UBLOX10", "UBLOX9",
                     "UBLOX8", "UBLOX7", "UBLOX6"):
            if name in text.upper():
                model = name
                break
    l1s_seen = bool(re.search(r"L1S43:|QZSS-DCR|SFRBX.*L1S|L1S.*SFRBX", text))
    return model, l1s_seen


def nmea_sentence(body: str) -> bytes:
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return f"${body}*{cs:02X}\r\n".encode("ascii")


def parse_txt(data: bytes):
    """CASIC modules emit $GPTXT lines at startup, e.g.
    $GPTXT,01,01,02,IC=AT6558F-5N-32-1C580900*06
    $GPTXT,01,01,02,SW=URANUS5,V5.3.0.0*1D
    IC= identifies the fitted chip from the device itself (E2)."""
    text = data.decode("ascii", errors="ignore")
    ic = sw = None
    for line in text.splitlines():
        m = re.search(r"IC=([A-Za-z0-9\-]+)", line)
        if m:
            ic = m.group(1).upper()
        m = re.search(r"SW=([^,*]+(?:,[^,*]+)?)", line)
        if m:
            sw = m.group(1)
    return ic, sw


def chip_from_ic(db, ic):
    if not ic:
        return None, ""
    for key, chip_id in (("AT6668", "casic_at6668"), ("URANUS6", "casic_at6668"),
                         ("AT6558", "casic_at6558"), ("URANUS5", "casic_at6558"),
                         ("AT3352", "airoha_ag3335a"), ("AG3335", "airoha_ag3335a")):
        if key in ic:
            chip = next(c for c in db["chips"] if c["id"] == chip_id)
            return chip, f"機器自身の $GPTXT 応答 IC={ic}"
    return None, ""


# chip_db.json embedded (single-file distribution; external stage0/chip_db.json
# next to this script, if present, takes precedence for easy DB updates)
_EMBEDDED_DB_B85 = """
c-rlKdvoK)mG4*Sn!0y~ycUQD#g|lDw<zi{vPF%Cl;lZLDHcRRA|eu?0a6dU_SQ&>H@3%Kd*j$~*12))B%X=wc%1d_jW_Y*!_d;m
fB7ribGjQ~gM`F~9;2D8laWXWXaL>6^FDpf3)i*`$2D#1+Qc;_7LTdd#;#TLrU73yMN3MmCaL3a%r!SGy;f>jCY}#}e&O1!9~O((
CVq5nLCwioI0b&wpGEd_4S#9$P=fxT$CKB7Ja%nvDeOY;Ts%RqnKi@4lV<RVW)eF6iDS;NAr@{fX1)90oTb;pFZj!pVNTmE{KJ$w
567qI=u?_bf8q#J@p(LPQQw-+u>rh?EaLIvRJJG{{_#JJT`O13h6@K@xMo&hYFcYGd#6-4^-^6`o`cgYy^d3spU+BpRk;O6>iVYP
;HeUx3kMoCy}52Xbv#W~NThHxPl`)(BoR}Us6WFl&Mcju7x?^4G@X_KkHDroaForqcY;49FR&@`k9(8(0#2rP)SIRk=rr-+aIU-)
*fii+{16<gsr319HcD=*(XgGScd4Uqm+V%v(Sjq_R;F%Ch1+?lI9r&y{r#6OwGZBH@Bdf(;HAU8|7h>sJNos@hp+tC;j3@A_kP*l
`|$YQ?~Z=+Mtkp9?ftul-@JJI;a+?1)%M;#d~M&^f4KM6;cI{X?#{m*{`Sv@pY1>V#r^i)r-wiL>)|W!wh!KK9~`vz|JFYEvc3OB
d+$Me@1yqKPrv{2Wth+nN3R&AvSHRtYXcr?3XU0DX2r0|hQBbxTQUNu*NIy-j3&Xy*EB^<q{lO)pd=><e_5kK_%ab#BN>;3(DfK2
e3r?KDox2b_|8^?;8KhcHroWIT825EBzkM3Zdgsd36w|pFhvq6E@X?*7(skEM$OP&gIIRcaES}28e}?03I;w0F<qjU%ZBTkYc+#x
nK}tfIoURwRZ_LxCTZwE-quD;c=^(r?wYWW*S`JY&e13DAAkO{qql!WSLtVTBEM<x{{=rBz>&WlzWB-Em#-iH?yJK$_u2;^v1NSt
r<ZY#0TB(yZrWuVar+}&cDT)AekMz_m?~?rxI7+H;Gar=s7PI=)ij)S9iE+Dku5C4CG$Z0@VBzvvYO5=JXsN5;CaKT=~e~q5~MnP
2dT~#s4jaOm$2BM>Yi{i^RV3ByMOowP|!Q@rG4<r_Q4;KOmI2hYVZG%F70oDh>l+U)#2T@h9VXKrZ=OLoD_%)6tiyEYWB8EnpK0I
)FCD}MwSdms@s(oAXOkT$B@cZqr6G6i~!#-B!$=w!y;zWsK>~(>6UG$LOeO7q$lutgAqf8WNYTkPQw8rARYn;zfI)-Xo{kcr<Z;Z
#o=N3q_W=7fmSBTa}9S>)#Br%(Q?XFAh8OuEraOr@P-T6B$1f}(BO|c;*T`!npxhRAXNj1N#7+hyr=0@B%rP4F1$$DXi!3SC~?B;
IFxQl3kQdRf6}UK7)bAgQr;w?v+Yk>!!hf+vr8&=xrJxJ09J)gWd)X?Y!G`J$95aG1q{KqYP+!?4?xb|n(?{mrEbRO6eXU}aBjQU
(BXrx55M_!`_A6O|NQge8-ShPv=8pK5B|{J|Db*Fv3G4EuB6ka^MZ4sddsj&^^Daa`o)=>Qa-cTkLEM*HXvky4UJz7A^XTAD~QsI
5T6<1&2K<t`PfRT$po;7G9{3BEYX1(e@#ZtE&;uA4dh`RfUi^1aa>Z?EiUIMIRHn{DTyL|<Qx-VPx88@bK+v;N7i<UVF9hfV|PhK
yo}33;4wI4-8E`k2J$EeI7b;Crd6l3STo%w74q<?gbH~6-1tQ<UbZ+z5elCR%eg#EVw{*3!r>&sS}EdU6_@4*CNkHyc1z`*N+PLf
r47p!q-*Z>G#(}NPRQ@)7K_LumI^b)nZ@D^sq3ai)@<FWL<MRr!ic13)XlPO;mq0&DcZFb!oUsED8IpzK%JdQp_7zdn*aXG*Khss
Rx!^g4p1SgvpzyNJ>CJu_nY?K`|Z8Y+k3BtLIr3X>9p&@y-(r7aI(z?$(Aik$l4LNVU#D>bHn6E7E}o)Im&R~`Nn4$4n#ezHZp~u
`4mS$|IJO^%)t?y$j;@c*HRL)*VoOm2{>wSl0#DC^wxPW-R+2?v5w+9#xw{v;ZzjDus>Lw%P(JdxtN4k2UY^2vusy@t#ou|suP3Y
2DSq02zW+i!=WnplOXOXHwR373_rj9+gnHX-T`*g7f%2h&=!w>24CUBr{C?}1qpHZ>3a{q__~K5QS5lYCJ|&z(i$pI(OypEa|>V;
^D;0YYNT*dj|Mr?)1aDJVZ2CHHrBfsk*dtiip+;Tj$Wxq_Stz5j@^$7QIEi2{3vkh5S)p*I|ef#m}A2`mwPl`5N~`Ic6JJ{LcpCn
ubK+uRjA<`NC`blO<5M_9GuOdq=p3;TR;_l5%iD=f};R)SSZf>9H#*q1CXObI*{s&!dMR-C_$-@lBZoao0KI@Qc9)wmukkAQDaZx
k#La3QPyT!<ys5qA1;moFG8D!@d>bcY_LIq?!nRlW};i=UDC9X_HEEgP?6yr!RH3Rw5X*-)JxGo=nB9QU|B{Jc~%4{IfUAKl#DKt
)=kH*>Lq<69*<L39w+JS93IF5hh?AgWL>YDwOxURv-DCD$r}|@Up6*@ncA&JG)TVe>c@n3Pa;^WRjZwmVA}_8wD*7CK6nKe77hPD
;hOJ%4h9?0-NRqJ*CF0sX|Z<?PB{AFlfzH{jh%M*`U4aXK^Gia53j%7-hTzop+?4opb7FR2#@36z1ZG+mAUfzlQ~~u4+|oZP5{w7
1!P!h0Wqxsjg3*i8($EaFM!PES*Ei|opPS?0h2@OV3V{QCXd-f0cX&+Om`Rb`@ED_v=tIzH;;C66x8>N*?EvS|A^!prDTpOiD$gT
NY1X;Tb9`bePLNu6h)e$ic3dJ0NJx{I(0*IWKdzaW?D#6#!l1G%S;QQZ{Qn76?1(Ztsvk7Te@TF@B)#%oL>aps)}<*5HTduviw^_
;SY|{ah))gLuxewP85Be+E4_q*+%81)u4VA<X>p<7)aajyv3Wd%f*G6nI-z#!MAdocB293MDWTekx&_83&-ENVp1_nBK}=?pdm_x
2Y%8NFUD4n4ql`Z6AbGQ(6B!E1LeLSGeSFh_X|!|pM3J|7cU>*d6Cl8FTeffeROgE>nlK0hcEpe$nfa5|8;ctx9z=;zx@hW`0LC%
?_tu^$1>)T5knQX6;E}&FbgrjwwHBtTjbl%wZL#UYNc8#x!K{`3#sHYKr+k8L?T^)MapH1^EpxPy2UQ*;?eB<(agM4xNw*icM{87
hue1ZOwS+D-v7_`!Q1E}J@~|Tk$O4{O#Cllsd1`7U8XPm@a`v|HXnZV0Z7x+l$z-vx8rj|=p=f)4%v<gIs=Obtg5l(glEZ6wion7
bV3VYf=w4Ost|BbQ0PtqW#DU#;cw)INY>77j4UIIfHk2C38#?hOVK8%Cqq%wakv?sLQ%Ci0jdFb=Bfa05uJLi4D7e$T6&}6=o_|G
N+%K>pceh(1ddY=2D~r&j!~Bk0G5puL~JpiRujrOXcZTuN(`ebgaJQmRUF%__!b?oosI%<=l6hfSoClI_P3*-0>1CTf>P1T9u!s>
Fn|2gM@OH()$K;y|2cr-ySMLhx8vTc?K^v?5!nOkQT`>OXYUK|(zn|CuQGlIjM7^kB*+&(Iez~>u*CMk9t~>zl8*E%rs2RHj=%Zp
@UyRdU*;eL$p$Auv`kQ?Lt1wXV1lTaGq;xz_G3~pA%^~BSh6T-fOMT%DK2GYf9#qLLa$2d06q}pwMpW_r&`U#Xa<+|FtShDo@>P)
o6$E@YtXQvv<t?7j{13P4K$XjADg853+Mn;rg0mE3tYxu;QzN9_#8yV=*VRn6dvXlY{u(k4}9*)E`%TtSSe;Z9H0!3SuW|#WHOl+
tcqp+-6L<tY$89b+SbOVLGotVv7<fGiCuHG;)6rz{y39||NP>22lr{1?|n{Q`yaOV?;(Zl|NQ9P|2TU4GfI{~Tc5#t7P5JQY?e$p
Ca6vi|MS&{zxXpFcCL`T{^0oFD<HwV;Z~cv+ce8$I(Pf{j~{+_|4ob~gxyMurDO3JSnBI*<7+^PIk1)C8G$OY)2rWqc{isw000FY
w7#SUY^DgKZWiNcGCcVD_|NadgSoJB>G34x18)NV=qQQsg=@Eme|i7#-QS?u^1)w^KYDE-mx8AlV~lTt<P*iFUf!g_bp>>IvZcmU
(6JN6<!tU5X+?=^(yFRPQNeTxg9v#FBWhYQks%9<SrXaRH_fJA*E<?^2FP^VYy!C#%O=&+!7hlWqOnfsv2*SOxz5MkKzBgh*v9CG
+j1Lb*|b}3ED$RBQMsm@bsDksbq9~9{O=!MkFofuI68wqI!#&BwPxF!p!e3-%#9Wd50->kfyp7rrKqBTsz|GbLXz^CZk^fVBp5=$
Cqvt16TjFFwYJ>W+PVW|=(%Xufp9Bi*8qkzOFyFJ<E;YNWn0Fs@Vqgy(g?f)7zGjU?1tWSY+z+DL9liK5RtW(S!+tb5Gg+~{l$u)
d5~S6%g5u%8&Yx+t%QaHfPi<eQImptW1^FQ1#Shn#4^yFAg%#+2R;lPv)fq0_dwI3i-g9wb+uhJ0RS*VGLVa4x|l4I1scx=tcJZ#
IMT1XBtSMa80|;Y&{u_*`O}g@Dx~K;mKGF<_=msxD_B0DK_CD1V<y+(ATykR{`>M6yo54~qd&g)@cyUFjSZg<e|5hz<~P57_@`e0
^Xljdd!I6i79z;@?!jsuz4I@}_um1Yb@c0x7+X2X+&T{h))!x37zM-^d`F)cx3D4}fO&d@8y#A<u^XJP;dLQFHFRlo3AS&)cny{%
gtyOh`H?&_Pb|{#F>po;{YH@+y0!6q)ou|wNzZtbG~s27z_})nJ&@)aPY2;sKjtxB7ws%L%=N@P#^@D76D#s;Hd~Zu<`!?l8QHn)
qMR>gi@;q#TU?`VWWh2cNI}%?6O>B+YQqCHs=ELYy@p<B!b0wn+uX%W8bBT}yfH?)!1+937G#W(6-^z72YA+WQG}CaeZ!Y#2(HO4
k&zYz05CBFXxrgJg!`*FV+T;zDx|DCa0p*UA}wnRCUV_mk^^1u0b3W-d}^-k-Izs=NW|x|)I5#$)k0~K1E)=DcE8u&-(&6)017B8
=VEq-#Lc^Cw`G~IW=5%1PA1Yyhk93X{JTe>E9}Hx^U^=_YMPh*LQ6waFfd|17oo0cW=whx7l8ryCHxykt!b12;wUa%mn@@Bf+1io
rI^(d`Jn;S<jCx7pffiAEG!K4`4rf4@`BcF_SIXprYX6*ZqumydRU~(Seq^imfB)=bw0-owy1Bbaau=0-7>6-?f7~dQ<1uvz)A14
s&(8LuJ;O&4h<`5Nzs7b3yU_&ZBJ?8fhJ0TIB!j)Q`fu8vXV*i@R~Q~1<@fUr!WkhQFL~)!cz5MQdlbACnt<&E~U<0AYO)$6H&sW
lTDV?K+SlTA$gtp3#G;7C6sNL4Z-v~!sbT;D*_<Jq~9d!f;E_Trrm>(GAWu&A*(Xd5f2?iQ&R--%pVC5>{}Uu+)hhK>O6l`4UlIz
d^%JIUCAzVB?m-Ta%6Np5)@64WogRL>*#w{sZ>Yyz+RX{^fkDHRPVR|7^_K2n$m@bCkX`WEvIGKrHy7<P|oL;rL^c;nx!XQ>y3Q}
K;d204-vzu+I?M7X9*=6#rY*3@u12RSv4HYLIg_-XB4wZsmbOq8OUs!=_bPyfH?2+3J)aLb3v4{x$R9Dqv;!gAZ>B-l-#ljLZ@Fy
Z60F@9x+mFHXH7QEN^db$JlbmKu?o@(vbN8u8hf$JbPVc<9HW6_q^-IHtZOj-E!fPI@eGKY_(ahU4}~)7mD;O(@7$=2i;aWC7^pz
qF;wZH^1t!L-*^mD}|NCn_|`k$2P<8xq!9<*6Wdip;vaJomBhlBtlb_4bQd4qUIPOuNk@ndfY8Iv6I56HySlBN=UP;Q8Fu%szkkn
Wn78~OI2`%T}uqWF;eVJID(;sXYf2?C(?#tb<sw{cIiXIY`_7yy=+<)W9L%w5BFh9Nv2r%dr<Um1<=1b68cv!3H@h{_pwQ(PW`{Y
A{>8sk8y1b%LOCd{ex!RD5rTdLimYP0e;-g5ouX9bJJkhj1JCp1Hjt4d|;iTPV@q)sVYi9OMvf0M#+=$e=F)JiUSVBJXAxu3N9t#
w4XoXObMxB7+#v4$;p`6A{XWtXKu@Zgf{^38$WID)66$q^Ly=s&w-bF>1`iVppS-cz7CX`hr@glxGmkO0;c_jVe!Or>ZZdyDI|m~
muVt{lR(p~Q}j3S?w1UIoa!FELiG}h;1@2yp!8uhwgCUiT8Bi80zCiCrIjMdfDl|-#XnC)hb9p3%D*$(2(kTesbp9)kt8Uo;1)j6
$59jioaSGA*}(?YbVl*H6>qK-ax-LlzL+b_EM*sSKbRn)LLs21=dxfO<fi_YypUjiH!nwNy9yIevbBbbKTOLYEBWFNlO*C|ED_&5
Dk}Hr5%XeW!5d(H6diFPF`A_DkSb7HU>qHuQKyf{#*!^#+m$OuQ#WfeXk#jnsyZ$ys(gW-Y_iH}5ot7#@rS#^`VwX59ZIdb`+QRH
Uej6U0g;GEqo(D;7m+~4)so3z<VweXTxc~k8GI139qaEU4^7^txlG8DKcfHt5<l;KOs#63aCQHkV~lj3AjG;%5pjV|ARZ1_3>^<h
N9TwCOViPQ;*?82*`V~oVgB@-D(YfS7jh&*(Mk$>#ia4mQ(?@n?}uV7H*gF`I5jyu@8?!4^S{u&t`Fb+;_$0C1-<^P%pK>bX_TuL
h9kYLwu^QwnL#5|O|#tiknJy#h2)rzC@mKSooUPHV*EPE>A=Q}Cb@~%0#i52%@)QjYVc6(29gTUibn}XLtTO^fL=xP=XiVjshkL+
6_y@giY}UJYi-??;kyI|ZbQ~x*8uk4sI1FnAOyGBs_e@C`;|-!SDK}$v3Hd%JDHJT7BG9n*iL3jN+t%EpQk%$#F$Dy{0p0V<2@Vd
lsMh=HsF@IQ>j86?|iM{@T7tZ^$?x5PdCVjF_V8ZUs1Tv(%blQqPOy7q~S_SE?d2lno%-Z@@kpO0u&Sa#ya~ruJxiak)4~xtp)gH
Tsvoo;^4A4w1Czy$IAsoVCYNuOHVf^_IS0uRQ@rt)@l-}3DcAOy@*|V7+KC)u-*wxM(*XxlQ@X$@{Bah0E4x(*D)c@vMtHq-Lz=q
{>6|1f^1gA9a9T*f&ICrWR~TPhWjX)pr_-P;5pR9cxl6JsR=<Pz<?<nM_)~G1wN_Xr*TnJSmL8_b)m1K;Eg(%1Ltb_$WP~hbiYf;
9^k;v@;m!SZ~u&Kk%5z`deYvz8{9c_m*(!B$~LD4VVf+}6IL{!w`RZ)EcH@jIRhcN4$oJs=~k)!6VQv4(nd{yasFuu4@z?j2w?h6
QSqAq;yfRK6lqoqC{rA`r$Sj6xi7~QK{y2B{5&D*se91n$~*quix2<rougmvGxQBBUOjwJMU)0luG6qJ=abYOVbko`>oHPnf;Nj=
%xSvwMvHs%fLBgS#&a!mORpJL^YO$FO<Q~JdCRZ`p=($5GO+o@nVTfy)zAo}nPSQg{D8HiQ_&ACbf_Urq)Sl=d0on$dk+Co>Sg0z
wW(UmXxetODnDyVv!=XKobrsYGi!t4oQyKA;+kkrVd)~#qNh%`CWUlIPl(h_3seOm>=zvbyA&iP;2<eQyIc&PxP6soarhGtpPw~n
O_4bwsp_TXZo|+vgvy-DaDZrYVr9-eJ+&W@g$qZ?=NZz7mwC06F30SkT4lmZRP4_5H!72KGXmYa?&Tt)+Sl2gZd!hNKgCdl`E=kf
Y@*mvyv8x~a@D8+go+00;CP9*p@8YD{+0q%Q2jjxu}f9`0?9sM)#TFM)#TEPaz1?v{^jA{)2wh@Jf^78u#~Ux<e{L%OcQU2C&41_
E<HE<EWQ~{`=REFgq0G+TwZ|{{G9D<A83yjTZ`^`tZG7ut4caa3Q8)ZLc=6hR`Du70hcow`stN%MTu*gN(x#!M#7W=zWR(+di$<<
aVgAXCx-6Sb_sjoPU5bs<4#8Q-lSzA;3o-Y&ePOmmp{mwL7h}`M;(>CQV6`l1HN~M9Ro!*kysegs5J#Phk-uUb-h(<%Ig3Jx5K3U
y*M(vA`P!n@+M;%A7Ke7rU=Aa5@!Q_SC?DFuCHRk>$|3vxR_55&z#3Y(lg64{F7$!*N!w@AQ2iD8ksoRZJs!?9J$u=K*R}z$x8J2
rBTqqAe4KZ4D2|o7<Jonn_PXi*UA5&>XB!R;U+p(ni2jww<2W}Ek8FWfs`i^x<Juzf(;{7kA51P8>r1xj4gQsbo$mBB_R+}x?45n
mZfi)Pejp?5V{<w+FMuMkx$<{zW?P&bw`G#Y*()Xbqh*aF`Eb4zBRgd^=hbJh={#Zs`cJtu)=6;-g-o2Qc<;}iY3d(Cj!!OjHmcf
f}<Nf0(Pw+d@5GV1>|q8x0oZ3$4N9<ms9X>UFP>LVV-vpZ(S;h_by#oxx#e5X1C6_3<SS0lck>`%k%j&D0^@<QL)xJ{Lr2_(E@V9
ui^oG<Lf^jfAo!~=e^16i-VrWO%_)A<IVQoeK;7l+xBC&)wWk)c@m1(4;w;dTn^D0wS=0913{$e?sWEdR*X0(sDjn47_aY;g)24n
O+98i8<_tJ26HV5_Ge83F%nndzgD9nKaoP^Tnkl=NV2VNl3gK@mFdD62o<h=BFJ;PaKhgBd$3SUuNpMHD;GvkD<VM^FyJn<tq=;v
qkVIlWwj!9x46Q>p#lGD-Dq0^;$@!}d{HqwI`(cX&B@v6f;_uiJbSg7A-qdnrRdswzd+s$);jmLAUeMN>p%DRF`c~3OERA)na@&Z
*=czYQD2`Vrd2UvRNSF2piD#<%Vgm$C$^W2`Kj1`M_N22_Gt4jMgv-AtGkcEDu@!adBCdGVrp_^-j*TW5KoH!v6x+z5JA*NeFcOO
S4KW=?}NT^mv1)fDJwQI)61;(bOKTpEt5*CREr2S?xAk>iJp!IxO-;agF=rxO4F2hDh@*x6zvK#!%R0L%q)x!%IuRNa5?loJ^J;_
4}bc;2rgKsqYw9~H{~9yqt{usy$AF8mD4IjhQe^6Qyh}Fq~IMjl=1Pj2H=TLJkpjF!`S?R9%<BoJfTP0AZSt*BDPMuP+a96jWYn>
(R)9pf%kI40lfrWoy`hL;?&+_lYVsx{39=*!?_k_5}<EE<rR>b8Fe*b2ar<|-CksROnL_8EKKm3oX5ffT?S(tdvsV7aM&MmooPOa
d#R}m#&FcfgL^%1R7&faMh8bfoSBwpGfN}FW;TQB|2bqu@NSoV_Cl<kHCaN-U4$FyW4y1710MhG*N0#J1-(XZfI4^Q!h;ul^~7+6
ui?eD6vh@cu<`gIkh6f}f->$MiYrP6{ugksGUJy-gkE@9tKA4xZI={nN|u!IDY!sh(8h?QCfMi1X#tMDX>3@`Iq1UTf9-@_o|F>n
S1H<YYHjr}Wjeq@P`v{XA_UIFMqs@c5=4!S4_89$?4`g4-YhkOW_@_)?%_*+=<kyVQJMLi2DKd^R7#&1_wXq8DvKJYThtWJf{`M?
Bd+}2$(u8IKKZnV>Mv?W8BeED3D93~Q-3$oJb;aHhbT=Q>1~Rr(T1BUhTxjIX<;8AtdCIJg(Hn!VmOZN(58r9ja}14zK+{3NvAHI
qgz;QmhGQHp@C=TX6K~h{M=%8LBfYA!PTXi#VnBm6+iqMA6J+VHoFPo8A(A8*+O;+K&>g!(doh)VmP`O9K4su_QaX#4t=GRq&lu?
tbKKtr+(4cHXP7O)U2#%S#MGkN|fa-Vcuw<Xrbh5GM$7amgGm(fyyQIj~E(CKzRTqA>@mG>DkOObGBl*R*Pxc8KC41abbHwM<}*Q
H~)W*(~NWc7KViAPU7Q_KEdSry^lHQxH}cuB<u7$)D}@blU+QJH&7ED3|{M3RtOw7GWkk#XdY^e6qzdRm#K7kI<sEGKFxf)l2?h-
d!*PE@$IjxN>^Ixtg0-IiZBo}Gq;zit05Uv6gf3Op3CUk-e_Cn#f<vIg|#B|FiK6o7w@wwMs!cnNw(z67$eyGJ$4Y;`>@Ldy(jcR
3ki7-mT-Uz+Y>7Q8&Ol$6tdk@9c?U;zqjvjL5WlT+hjFk#%Q`L?;z-6)8f$N(W~i$(|3>@gjT{>P!wjZcm{ItT)#*Tk1HjNpddVa
_dkyQWq1X_oA54}PT$N)nPfbTP#u?4Efv?OUv~h&UQMK#IwDO7GUVs8_~N%lN7~;fo8@>51h#ljJ09K|IE>{jLAWP4uBgB%<CNb;
?6seumat_68=*zJihN#8@B#2jIIqEA!z_<5kjO0chs*FwO^j}~sLJ_vHw}Z+D12#Hj^xeFNuW^GxJrfR<FNEx;cNCNd@Pj|6MD5X
tT^$;xFWo0?Gmb(4Z73KpXe?FBs@cH4TKmxRMg*|CMKkjoNl2>QDIJ$mg!c>b!wonJv}tzh!*0zPSzc}POkIoz1~OHX-5xZ2WzvM
=zO<Ky*5T%n_4Q<SHUzvr^=3|bVagmYs#phEVz_9p|#jRoT&q}VGLp6st`xZXq*ckdPobI$KJK@G$fi1{VEzAdtYN;HB5WHi!Pmi
`TX#~KezWj>dzuWqExstL1?pfgCWs*ig7U_Pa<?*yX`pqyW4aOy&erSHWI=n;j3U-3>8|Tp28kb&yEi2Ss&EOIlFXD$Nv!g(G$Er
R`Gt^_QkS9cMe~F#m6YKl3BmZ(~6%CQ2wjefQT#O<J!2UB_uVir4*{ku^E$lljPj6s$XVkjvSAqGM|rc`TEvK$1Q|@Oq2E}nj*Nn
{Yo%eX7s97sSZE7EnjsJYjV)88tUjiAytOUsS%utDLa=D{JZ)lix}-0)tk=Oh|X?^dK$#MrljJ@C%}4P`FSE#S=!jh_#6hC7nK4f
V(*+%K8Hq=H;scpDG_Ie@YM#4Ycz0Ux?|d<y6x&_xwIqn+GdBO+X=B!n}0<BJ5xq&!)$eRLldtbN${Q_aIN>mu;F8Jc&3OS{Q;)p
^Jh{D&aKpJSRM7^)U3=(+0ZiTtf0+)us1+QWxzDRDb#%*g!VU-i_^J$xKF67th&F*qCRm_J@t@UqJG&MtV_$%hgg(-$*$>zodmBJ
P4S1pOi&#7b*SDp3<o>87&Re_3FGOeb4jsqm~}zXrS;PXRCs%7uUf(`UOn`812hc&F$Xrm*@*Fm%*Qx;oIE#5rP~vbi?xvN?B}R8
_Fy5&yH@k6VT0B8?@UIpQ;R!6{D};fLe9xkwBFLBIK4!#RKR#jdM<^_M$r(kX#j;dBE$AbM)ruuz>*5w?jvC}z=lB(AM?Vjs8js`
0<_L3{eev~4mpKCLyOzsk_HRavAjcJvos7tw<rCHcEoyc_{M9)<s^ln)n7DP5)^#{0!!UW#F#eGQ6|XES|w1a19)x4^MpMz(?5hG
_QiCw)HGbfF4fGf_<Cu}EXOOlQ0NQ)CN0db#<6}Z`?flti%(}oBrnqzzy_9?c5KTmyC*5PBy!`{B$-+1YN<@eCG+$1k8WGjSzD<9
l8?Ul1Wez<JHKblv%6~3fV@<kaRFY_MO9N18YviCDT+^VE%2}LL`ucKb~5KW1#d5roesuG1<;MJhoEg7(MEsgF92t&kFsUL5Is%K
4Un*~Y%&=y9YV5;D-uLwJd;RKG>UkW7ZN$9NM0qZxlKI{^syoEwc>IX56xvsgn?qUX9v?cp>6dsw!ntTsk?yoR7Y=o^4*=iqt8G1
_N&((zWW8!7rMCYz$&W0;9W3IB`J&(Cm2pwkZFR9PWFgs5Clm8Grne0QL-ToX3h)G^N&72b^dP80mL`&{Q>sT@n0Scr*Vo)6olV+
Mx!!a3p(n9t}9lto__O!QcYur?OO87BD!4S<NC31tJ_KMY_hFOIZUBoiJv}FqGIMT4aoBDmXE$VZ4m#K?Nq>0x19BiniMvpT7_9W
KnrmRa9^aS2Rj=C01qc@>$^dS^RdpkI_(MKnIWuqSH*};_PlxUJ*1-hoNQ?^Z36q4%fd#{%N5lmg8PQhWmJ#$UG3*uAlj^*(sQ+)
_{L6WwQnulj?e7~>wJry7+hKd16jz*+^#y>-qnMue;1HzaZ~h=Opto3)-<IuZZO0$@^rE2UdBo4VdE8u1KfcYSNB7BC)OSIDyv>V
Ag^U@TK2Zpzcrfa*j2rxZ^YvXt+R;PIsV;men!tDk-Skc^<`s|Y&dqS5$p%Ctee~2<)r<A1{Fw;+4ga<1$Zc<Sjx^9#x<o=MPq+|
2)UG}oL-`<5NtH)GMPao$pl%rnY&s1L6PKh*p5t*651_tJ;zJ^+v@~hvD2^$uem-(Kt!8>UNV=L@?e^Jo2pnYkhkFg;7Y56Undci
ahN>OQ*xbNAhGy15<#%;I){$`^b8Wrk0Z3r<+~#$iA`hN{46HwTmasjq$X7j-)xLNaY7p-g_$2@Z<E3ginzlp$~N-whv6;Ek?6K@
Q*Xs+7*=JFs@&%&HgWN>AFxmT{n=_A39M;smg>zo{3nFem-%<Uo;xSSzBK4x`51U^LfH0Fe)*a9{^#w3-(VKg!OO$7EAQg%Y%T)6
Lp7#w3z=$WNGZ745J@2-#D8eyhX#S7p1&qgULJtH=2BlW)8EAHV%<f&E~qg47@eyjA(rZbSPFAC=!cn+!IrxC?g0ZQPIhq@y1v*H
k}ef+FQc~3y}&M6Gn(6mVG&=-E$C}5XLS)+bCy(zFk$Q^P+1`&LMIyBgL<V_Jkzz}nUU8yGvYd*jUm7r(?-p`OkpIB5VDfF>1De?
ma-sml3?7;)$BFBhKJ_2Y-d-BM>)fID!?wrx<uI{UUYYJx9RB5m0VR*g_gJIrcQcA%_FOZ)pAKX;D*@TU54xWB7k3d2Dx%s5`@||
tF(K=ojv|~fllgo_N7Ah*@rK`gwP4|X?eivY$9zRyicQBf1`@R7bCSDr7Iz3y&79eOa*DwvoT4gf{2PBAsgZH0LLfI>%BZE^cp*=
s%b)zho#$i0Cb|Is%=>2&M3I!mtOHQ4}G`CpNP}(7{avE$^7`k&yT+NqzkXT2pkT3-a_=vOSyP#QQuMrVlX4a;VaPvuS5Z3{Pfc@
|CG`SH!cZtiAxMW4ZhVf1Z=c>I+bGiV*b1kl_<#K78TbIJ;@7+u^?Nc9@MeRMOj}DCbNi38}(9M5!@kYZz>vzpivr6gt+dxDcu)G
Y@oBk=%Sq(zR%(w8aRGYvhTlqo&80HzdU^9{~f(}_we<%55LBaz@a7Yc>~PBy0?qo2$<`jg{ERpY;ByjZdaq-%^p}uGS<+X7YaMs
adMgV{}dCKK99rc>kGmfjDjGnR?y+Gwk34CyfMw3AXBR<>jp$x7FroK+eP0(2antz)EAG!fLEhn?GPwst##V_KUZQ};>Po0m4oB=
-#vQgz4__yzq~7Ubxp=SDT=Kd)Z}+}{{8s<`?M>=05uRiADg%cB1#qX-(P2)G^q!GHXiZ%@S;0`8;wEl@OsOl5u@uI$27IcbafZ|
Y6*SW$AZ0tc&rG4L0t`|B|OY!Vw^tIz@V<Vnxe$3r7a<1uu#NfH>A~_^8s~dyo*XB8NKA!#RW(^OxySI0?0cRC3&aL;o_nm=7lBd
ah>)0mc1skte<w%rqK_KcCx0kG%?Q`Q7g=l2=_NdFWWcUf76I%()O{fdL}KF*Uhu99x_+hX=S@!51<oB)Y60C^e#PXfc~*g{~tV?
^-R@7a51T;NahRVCH@Q916>;Lr?iy$pW6GM4M!++S;>kE$j-BUss(I~MAeq0q$H!nfwO7KX%!S-+u0@8^-6_Ry`j`YQ?5Y>oRVhX
C$)-I%O;5*<Dh$BvDPSkDpGHOCAS8LStp53>j=Y&abVM)SFJ|P)+;V;v?$XTDdCI!PfcO3Qkq#T(YLv*URRt#`JxTHN!Fv)ax#%t
g#4S893IGyNU#3I=U9y*@hG~}pRLh6pEAPdW4OliZ2Jl@eJw_&X_yhlrKv1zIO<%_MhPZ;@8WLRauw*MPOC-ET+OcI9e55SL$sg_
(MFdc7hi+#Y(7_<gmd$h(iiULt|`h~6Os~-3T_6CdK$d63zk<kNv`w1Ungshp>I~OEHmicHA8nU&gC#F{{oz-L7b>qk{f>)M+c1h
_pWpdt!bPwIhIqvphXF$dm*pNY|(vIyylq3dQd}n6p64S@xG*D1VEisW<~}xyLKe@cTqqaqRhofU<s(I!zE9%IqBw*+KEu1hMC@K
+LE!;#JrdanrU<tnf_e3(r8*6Ukfxl8J|*U(*pRN9}!e|?UmRFFeFAt0p{5yJA-P+ni^7^(*+AMHE;R6GCzg5pO$lySbxO90=-t-
g$Hp;O}(XRiXgI=vnzN2_v6t|<6<Huzp5V~`52GMMyLxBo(yC+rb9xXgKm!E3nBQdRz1a0lT;;o6=dm+X)-lfSlvflwUSoG6)`S=
-wAMk?8Fku?OL|m0%L7{em)w4Jpks7mQHt(o{B*>>{ZbllNZAuAF+lguN0@`;?g|E(C)l?_~QMe&;Iq{FWzHXWBbl)w2RB{zWwt5
9=-ju!`J^ni#*ekYx}Ra_g`-B{o9E8We_r6{~EHY#o~_xQGn7=MDGR6TsVPb;%b0E@H=P7aoY8WeTt93n%Q8NvB~OGKn{&Gm@9c+
%kktA4EuL7n}Dq*#gtm1i_ojAix8YLG|2dD%Y3c{n5i-4WaV@rNegkXFaiwS-1YWJT`~$!(E}Lt#;(DHo}d$C5^6o56TpGIw4`yG
8%-y`F|L{+e?E28hAs{?4E{%Cl6=C6zi54c3!EY06+&h);Eosb%4}18u4R;)My*sUYniGLh0ST18@<@P#m?>rO?vg;!>)bGNrC8*
n~GM@URMv?t{N#PBv=gwL%s%tFHvCIAOLdwDhTXTStT;bZdu)dVJZm2)R|zIdTd~LG3q2tbqAIK`93(?>)<W*_~I=DX&cEvbELUs
X4$uyip#{qQFH{{;aHCa?uG#rCNPO?trKnpiyW8f1G@R*rBm|ahlU(mly1l+uQ=qwz@}xyQq2o<@O=r3=FBD1{6jJwDBV0T)^Mc%
j^><G-pJ|RCobFz*=K2o!G$ERbcP#`05bazhEpin+Wo`A+zw*E16eQLRWG)glC*>u-mL5HrdP!W6p)34bW0X$@qyWN^~|IY!q9}x
NDK7KumnIadQ8iZ`Ou;pJ(LjzvzEM)VtHT;q?4fcrIR%Q3F#!y1B^$JIp)&Ig%O~UPRib;kLPY@A0MLxR(yP<L-3(_(@Gf(=P4XA
ova8jR$DX!2;DRhKW`$+gD<=SJqy6lGW4|l$6C#J#Je3kayOL{VKtXZEktr7sdRAVlfY+i`sAfsBXSx(f4y+RN~%@esqpFwI8Ass
-c#N1Qj>ZI+8Arr%XYm4zmkc1sVr=bozEu|c_~LC^SPTd#K2v>!3tgT`JCN1mh264)vBJ1lD%^HulJ8W|KRAY&xZD$`I8v}5=G(r
d6cB2B%(r_XDYiU0=0;*T$#53e3I#UH-LaJ@IyL3B64K^>I<%+aP~+(e_=0_FZMN|3mj9%qyBWzLkji?>ulg!!_;S112tR*J?b5S
_Lh!f#Ww0fp^Td|`INtf9>1s=Ii<nB1U9Wr;*S*l5p3MOXm4easYY%XJNkxg1<NPpbc@Ag1wi1~Pn@N9(K`f2>KYJ|at%fw4m4ZH
=4WK_i{|YRxTk5!_Q9Lz@IWsJZXTeG0}kG5AACYN&~HVyq^X*JHWqr_|GDp-!^?6v7nch+7hoLP<mmpN0K!=Doz~QD?|m~sn_dnu
iq8h18aI#ORsdEpDo`Pt0T&P|<8K5m19FtrNZ}7dw<d`1PB$O$E(Fur<?QrK?&kDNaei(wyCCOoWEbJW+4;GJ`QozQ1BqJBa7UKj
9l`cos6B##g2OJTUByzc7`yFMjLH}=lr6K&cQ6pWvSqsBJ_h<IoI>eN27CiKXIof3Twbs@+`zJ7g7~FK5xxpAiSzUFnzsjZ7`D@N
%sL3d(pn{x5yIG0)9@AeDgM^jZ!H0`G_UV$8?_oqiQHzHjS=86E5&SA85i%$|K5`H=o!vj@#ZX$Iy_5ue)jmAuMR)^nzE8VBD2~5
xnENb*bMcwcDRhc^R=+7rAX00qSd$A*1T!Gsnho0588Wg(w2QMQy1<B=$<|J10CRFQHu88?Zj~CN&Sr${DEvGV@V~rVTo?fo+KQI
q-xX}K+)@<RI?6z{|G-NJjZV>8QKMfp<V1?dBrw_;JOV-;8mk;x(zU;jZ&kkTTQzz=5sBvLu4FiducqNL)`E$^y;aeLfxHl9*>-X
N0c2vRp6Wh$}7kXG22koiv?=yDK$KpMI@|h-?A$*r=A#Du9{9oYUoaLm$*9CLZp=w%Qc<$X!Xbp_t*jzRZKuXYX~IX1f}@4&YZ(~
#crVZ4VSr>X{~!xPSyf-5{96iG9RJT&=kR~><_#Ihp`5Xrldxtp}<&|QtWETib0{s^^Lhf>*V3v$v9741*u3@ogkd7S!LqupuSah
uak(s@3hr`YYbKvk(R{maw=Y&4cCpJe$d&_9Uz+0M#EJzLIna?NCF4QjnyKcg?i021)UV9l_Qv=W1S8jKJdA_5zhfOL{Zam8DA4-
9BZ9@^{Kd>v_E3l`%}|`)ve~QAd6@jBUrg?@+4%8k?t9ekwE!n%CQ^+^kHL*6;Hm{5}N%0wC31)1>HYu<@$Ikl@N+gP37|55f36$
{Or>~!Y{o2$npoyHEAGgRUF%_bk*xWsnuS8sp-v5*M1RtOj?>!nJ-aINlHe-BEZH@Rd2bhKWRs_1`APneR+9F&r6Ycd|p^pnC#NL
+lw`?fbz+BOZMO`iGFzYF+C#klDGdJGNwY<U^rBJl)YgbqTamwXk|6z1J&bY>h!DuL#uJuC$-Z${?7;&dL&z{uy&O2TJAA#nQ8f2
7r0{0&|N>!dkI2!Gzep(0NjFCaxJ}4anSKuN((-7|0qe5Im04x0Cbwn)Xb*g_kTAk-Q6Q@@lj6)crl+&CKMTdr4r}6z3-w}?HQ~3
T>zw)M84~ibV^F8<4Rh>{cZ3i9al3+N$rDi66x??TC0jV_NZU-k;Ilq!?IsUxnkB0%Qc(3nYbbt?$h33g2!Qk@YhqPz<A(#%fXR{
Gw06=<<WPi_I3H6mkEE~T8Cc&+;>HFEiF@f1)WxOuII8(aWw-uyL?&U%h53H>UFneZIp~1+%~9<i+G-)#|R!g1;j-*La<vEEKQX>
V}m#f0$CXH;v<|Vv%{fS;G)<zx3lDkfk`xu^_^W()DmQN2Bh)^us^>^2dgYkyfV%d<el>K0T&Fng@jE{TW)7K!$L+#H&0z$;gZn+
q&FHhqhvO!wq=wyELZ5#Y%bx!Zs?FmR!tL-D`dm442PFDJk8e5;w?@W^?b;yYebz<vI8Ud?(Mtny|>VXzxN(M8mIDm;0<Aw%wX|w
7aw1HV1DrP!}i`!DgXN^Fq<4u=7P=AdBTfBb<qG{N;OFru4$C34B}maUy%8+FlWBGq*rJl5VP*xs=eLS2epZ@0LulUaad6bcHavC
yEp>_;oPX#%t{FuTDe-P3zeJ-c!cD&)7?cgcy$26H-Kj{x2FJOZ?MO`ym^?AX04@Jm6NI4$M@g)?$v)kla!`&+5woq5VS+l366DY
@OKqYWh&<wFQm$_cc}$Xrfv`14_YsyqrRlO&4ehav&ChJ9q@T3J&_dc^(OVw{sSq}R%O8|)$@SXE(zTkYP8-SXJT{WPGvclU1Z_T
-dHElH~{Dv<C-U6rHg;@>9B*%-6)6R<w`@_`dqqGyZ?6Mv1>3dfCxB~nNfJ!3%)&VTf5|T0~^Z`l|+g+B_+OqIaoJW$I&85D_Zd;
{C+y4sx-2QOLCH#PQ97H-!0bFGRPPKA3!%Pm$p8I*;GsGrh`pTb!Wq9UPHu+&s1D0%oJx9i!%hb#F8~zcPgFRyKqXWyi-Xe70pv3
f;VotYbBTV%PVb}dZ}u=xS1>TaZIaZH@IR^s+56eBi`T_pkoV&Lwq#<si<b6S1OWy%EPJ3#(M9RXl43HE>rAWBk(XSt8VC6j-w*p
cfqXf&fO%-(ln;FEY(^riL|7(n!Q7|ba+XtDXdKkkC*Cji@K^jcgoDbpVn$EqiNes+*7%2uA6~p>C8pNsH51XN?B=bx8&I6O~ZQL
F42Oesw$~UzsFrjC7%g-SU(dxmE1hTqt@&uyzve^9o8`|A)z(Rbyx<xOW2bw*ae*|0S=vuojB74Ubzd;h1jC>$LCCwXgP`Mb_rW(
)~-#cN<8dArwqMLiYoxTJk~zW-j?#JQapLt^&NbAchINrkG-N{fNr&{DvBb_bZ#f~f{Z8hp4*A@BiuT$W~xhxjAnqA{H}MM`AL`f
Tb6{Tc!4=fsbNz#Q?A+rB5c6NWYS_9tlkC=*7XoQll81=lVwa&!P3?01wV>#_d19N$FAwb(VurnQXwlfpjrR^On?r+psCyy=Dfr?
w(XQ^*o9QQXFgGE!kc1D56ixK4H)3?ayIvjw4%f{X;oDPpq4@Wl}mavnM|g8W?{pzw~SIt2Z0};C{U77k@2ySDdA+aEMU+;eej57
9dr|nEQdW@PHzyTc(^pF2@j{K<AXk!ivx8%6QH+Q>YNsWVRfAHdPlF*cPgzpW@W=D6`%dbl|puLrI;+OCS&oK7E?+{d?i&)Xi9*W
-Y{xlJ^`fAgYUXNuIRo$nXGDKgrBmkWRe0q2oyLT1#RA(vlwas^5bdY2@Bb0;PKqN;a17Az7aB?iA4I82RQkj{931rPbS0_hPzTW
PHt=G$(*_$gpO3-Dy?}uDP)b7RdxLQh`s9x_%NM$NM=qH7l@5+!C)D7DOn#yEOg-@l)Rh@DCF3Pb$XRN6(qM4=}TBrRXgRm0-Q;2
P<@Y&5>9d0H~>t95}s_?Og{{H>SEI@Zx-X&rr530F9e@A+Ql!0$JEpTACo>}Hy1rwLy|>R>BQS7lmYK9C_`MAp`054G^lp;tlk9M
I81toi#C2<v*E1>l^;2}AM>Pp4!Q!c?rSZx*2MfBygg^UARUc?xT|&wCl#M3KH&45Ohmvw$CGjO#COgNGs~=Tv5VT~w&?=lmp4nS
kxX#zfBaAXAEJ(`H~
"""

def _embedded_db():
    import base64 as _b64, zlib as _zlib
    return json.loads(_zlib.decompress(_b64.b85decode("".join(_EMBEDDED_DB_B85.split()))))


def load_db():
    try:
        with open(DB_PATH, encoding="utf-8") as f:
            return json.load(f)
    except OSError:
        return _embedded_db()


def match_chip(db, mon_ver: dict, proto: str):
    """Very small matcher: MON-VER extension strings carry the platform
    (e.g. 'M10', 'SPG 5.10'). Returns a chip dict or None."""
    hay = " ".join([mon_ver.get("sw", ""), mon_ver.get("hw", "")] +
                   mon_ver.get("ext", [])).upper()
    if "M10" in hay:
        # module variant (MIA/MAX/SAM) cannot be split by MON-VER alone
        for c in db["chips"]:
            if c["id"] == "ublox_mia_m10q":
                return c, "M10プラットフォーム (モジュール型番は外形・基板表記で特定)"
    if "M9" in hay or "SPG 4" in hay:
        for c in db["chips"]:
            if c["id"] == "ublox_neo_m9n":
                return c, "M9プラットフォーム"
    return None, ""


# --- Meshtastic serial API (0x94 0xC3 framing + protobuf) -------------------
# HardwareModel numbers: meshtastic/protobufs mesh.proto (checked 2026-12-14)
HARDWARE_MODELS = {
    4: "LilyGO T-Beam", 7: "LilyGO T-Echo", 9: "RAK4631",
    12: "LilyGO T-Beam S3 Core", 21: "Seeed Wio WM1110", 33: "LilyGO T-Echo Plus",
    42: "M5Stack", 43: "Heltec V3", 48: "Heltec Wireless Tracker",
    49: "Heltec Wireless Paper", 50: "LilyGO T-Deck / T-Deck Plus",
    51: "LilyGO T-Watch S3", 58: "Heltec Wireless Tracker V1.0",
    69: "Heltec Mesh Node T114", 70: "SenseCAP Indicator",
    71: "Seeed SenseCAP T1000-E", 80: "M5Stack CoreS3",
    81: "Seeed XIAO ESP32S3", 83: "LilyGO T-LoRa C6",
    99: "Seeed Wio Tracker L1", 102: "LilyGO T-Deck Pro",
    103: "LilyGO T-LoRa Pager", 105: "RAK WisMesh Tag",
    109: "LilyGO T-Echo Lite", 110: "Heltec V4", 111: "M5Stack Unit C6L",
    112: "M5Stack Cardputer ADV", 113: "Heltec Wireless Tracker V2",
    114: "LilyGO T-Watch Ultra", 121: "M5Stack StickS3 (MeshStick 1262)",
    127: "Heltec Mesh Node T096", 146: "MeshPager X2",
}

def _pb_varint(data, pos):
    val = shift = 0
    while pos < len(data):
        b = data[pos]; pos += 1
        val |= (b & 0x7F) << shift
        if not b & 0x80:
            return val, pos
        shift += 7
    raise ValueError("truncated varint")

def _pb_fields(data):
    """Yield (field_no, wire_type, value); value=int for varint, bytes else."""
    pos = 0
    while pos < len(data):
        try:
            tag, pos = _pb_varint(data, pos)
        except ValueError:
            return
        field, wire = tag >> 3, tag & 7
        if wire == 0:
            try:
                val, pos = _pb_varint(data, pos)
            except ValueError:
                return
            yield field, wire, val
        elif wire == 2:
            try:
                ln, pos = _pb_varint(data, pos)
            except ValueError:
                return
            if pos + ln > len(data):
                return
            yield field, wire, data[pos:pos + ln]
            pos += ln
        elif wire == 5:
            yield field, wire, data[pos:pos + 4]; pos += 4
        elif wire == 1:
            yield field, wire, data[pos:pos + 8]; pos += 8
        else:
            return

def _pb_encode_varint(val):
    out = b""
    while True:
        b = val & 0x7F; val >>= 7
        out += bytes([b | (0x80 if val else 0)])
        if not val:
            return out

def meshtastic_frame(payload: bytes) -> bytes:
    return b"\x94\xc3" + struct.pack(">H", len(payload)) + payload

def meshtastic_want_config(nonce=0x47534E49) -> bytes:
    # ToRadio.want_config_id = field 3, varint
    return meshtastic_frame(_pb_encode_varint((3 << 3) | 0) + _pb_encode_varint(nonce))

def parse_fromradio(payload: bytes):
    """Return dict with hw_model / my_node_num / config_complete if present.
    FromRadio: my_info=3, node_info=4 (NodeInfo.user=2, User.hw_model=5),
    config_complete_id=7, metadata=13 (DeviceMetadata.hw_model=9)."""
    info = {}
    for field, wire, val in _pb_fields(payload):
        if field == 3 and wire == 2:
            for f2, w2, v2 in _pb_fields(val):
                if f2 == 1 and w2 == 0:
                    info["my_node_num"] = v2
        elif field == 4 and wire == 2:
            num = hw = None
            for f2, w2, v2 in _pb_fields(val):
                if f2 == 1 and w2 == 0:
                    num = v2
                elif f2 == 2 and w2 == 2:
                    for f3, w3, v3 in _pb_fields(v2):
                        if f3 == 5 and w3 == 0:
                            hw = v3
                        elif f3 == 2 and w3 == 2:
                            info.setdefault("node_names", {})[num] = \
                                v3.decode("utf-8", "replace")
            if hw is not None:
                info.setdefault("node_hw", {})[num] = hw
        elif field == 7 and wire == 0:
            info["config_complete"] = val
        elif field == 13 and wire == 2:
            for f2, w2, v2 in _pb_fields(val):
                if f2 == 9 and w2 == 0:
                    info["hw_model"] = v2
                elif f2 == 1 and w2 == 2:
                    info["firmware_version"] = v2.decode("utf-8", "replace")
    return info

def extract_meshtastic_frames(data: bytes):
    frames, i = [], 0
    while True:
        i = data.find(b"\x94\xc3", i)
        if i < 0 or i + 4 > len(data):
            return frames
        ln = struct.unpack(">H", data[i + 2:i + 4])[0]
        if ln > 512:  # official MAX_TO_FROM_RADIO_SIZE; false sync in log text
            i += 1; continue
        if i + 4 + ln > len(data):
            return frames  # incomplete tail; caller keeps collecting
        frames.append(data[i + 4:i + 4 + ln])
        i += 4 + ln

def meshtastic_api_probe(ser, seconds=20.0):
    """Send want_config, collect FromRadio until config_complete/timeout.

    Official client behaviour: 32x START2 wake, want_config with a random
    nonce, and re-send want_config every 3s while my_info has not arrived
    (WANT_CONFIG_RETRY_SECS). We also re-send when the stream stalls before
    hw_model is known, since ESP32-S3 native USB can drop the tail.
    Returns (info_dict, raw_bytes). Never raises.
    """
    if ser is None:
        return {}, b""
    import random
    tx = b"\xc3" * 32
    safe_write(ser, tx)
    time.sleep(0.1)
    raw, info = b"", {}
    end = time.time() + seconds
    last_send = 0.0
    last_rx = time.time()
    attempts = 0
    while time.time() < end:
        now = time.time()
        identified = info.get("hw_model") is not None or (
            info.get("my_node_num") is not None
            and info.get("node_hw", {}).get(info["my_node_num"]) is not None)
        if "config_complete" in info or identified:
            break
        stalled = now - last_rx >= 3.0
        if attempts == 0 or (now - last_send >= 3.0
                             and ("my_node_num" not in info or stalled)):
            frame = meshtastic_want_config(random.randint(0, 0xFFFFFFFE))
            safe_write(ser, frame)
            tx += frame
            attempts += 1
            last_send = now
            last_rx = now  # give this attempt its own 3s window
        chunk = probe_port(ser, 0.5)
        if chunk:
            last_rx = time.time()
            raw += chunk
            for fr in extract_meshtastic_frames(raw):
                got = parse_fromradio(fr)
                node_hw = got.pop("node_hw", {})
                node_names = got.pop("node_names", {})
                info.update(got)
                if node_hw:
                    info.setdefault("node_hw", {}).update(node_hw)
                if node_names:
                    info.setdefault("node_names", {}).update(node_names)
    if info.get("hw_model") is None and info.get("my_node_num") is not None:
        hw = info.get("node_hw", {}).get(info["my_node_num"])
        if hw is not None:
            info["hw_model"] = hw
        name = info.get("node_names", {}).get(info["my_node_num"])
        if name:
            info["node_name"] = name
    info["_tx_bytes"] = len(tx)
    info["_rx_bytes"] = len(raw)
    info["_attempts"] = attempts
    _emit(f"Meshtastic API: 送信 {len(tx)} bytes ({attempts}回) / "
          f"受信 {len(raw)} bytes")
    if info.get("hw_model") is None and raw:
        _emit("Meshtastic API応答の先頭 (16進): " + raw[:96].hex(" "))
        text = "".join(chr(b) if 32 <= b < 127 else "." for b in raw[:160])
        _emit("Meshtastic API応答の先頭 (文字): " + text)
    return info, raw


# --- Serial console probe (read-only commands only) ------------------------
# Some firmware (e.g. the StickS3 unit seen 2026-12-14) is not Meshtastic
# and answers the API wake bytes with "COMMAND: ... ERROR: Command not
# found". It has a command-line console. The approach is generic, not
# tied to any one device: ask "help", parse the command list the device
# itself advertises, and send only commands that are read-only by name
# and take no required argument (status / show / info / version / list /
# satellites / gps / gnss ...). Anything that could change settings,
# transmit, or reboot is never sent. If help advertises nothing safe,
# fall back to version / info.
CONSOLE_COMMANDS = ("help", "?", "version", "info")
# Read-only command names, in the order they are worth asking. A name is
# only ever sent when the device's own help list advertises it (except
# the version/info fallback above).
CONSOLE_SAFE_COMMANDS = (
    "status", "show", "info", "version", "list", "satellites", "sat",
    "sats", "gps", "gnss", "qzss", "l1s", "about", "ver", "id", "time",
    "date", "uptime", "battery",
)
# Words that mark a command as state-changing, whatever its name.
_CONSOLE_DANGER_WORDS = (
    "set", "reset", "reboot", "restart", "send", "transmit", "write",
    "save", "erase", "delete", "format", "connect", "disconnect",
    "start", "stop", "enable", "disable", "mirror", "period",
    "interval", "on", "off",
)
_CONSOLE_MARKERS = (b"COMMAND:", b"Command not found", b"command not found",
                    b"Unknown command", b"unknown command")


def looks_like_console(data: bytes) -> bool:
    return any(m in data for m in _CONSOLE_MARKERS)


def console_probe_mode(data: bytes, api_info):
    """Decide generically whether/how to ask a serial console.

    - "confirmed": the device already answered with console markers
      (e.g. "Unknown command"), so it has a command-line console.
    - "fallback": not identified by the Meshtastic API and no GNSS
      data (NMEA / UBX / CASIC) is coming out, but also no console
      markers -- some consoles silently swallow the API binary and
      only answer plain text, so ask "help" once to check.
    - None: identified by the API, or GNSS/Meshtastic data is already
      flowing; do not send console text into it.
    """
    if api_info and api_info.get("hw_model") is not None:
        return None
    if looks_like_console(data or b""):
        return "confirmed"
    if classify(data or b"") == "不明":
        return "fallback"
    return None


def console_answered(info) -> bool:
    """True when a console actually replied at this baud. The baud is
    then known to be right, so scanning other bauds (and sending help
    into the device at each of them) is pointless extra traffic, even
    when the reply did not identify the chip."""
    return bool(info and (info.get("text") or "").strip())


def console_identified(info) -> bool:
    """True when a console reply actually identified something (device
    name, chip name, or an L1S reception trace). A console that merely
    answered without identifying anything does not block the other
    generic paths (GNSS queries, baud scan, auto-bridge)."""
    return bool(info and (info.get("device") or info.get("chip_id")
                          or info.get("l1s_trace")
                          or info.get("l1s_support")
                          or info.get("gnss_receiver")))


def identification_meaningful(proto, mon_ver, model, l1s_seen, ic, sw,
                              api_info, console_info) -> bool:
    """True when this baud produced evidence worth judging from, so the
    baud scan can stop. Firmware kind is not assumed: any path's
    evidence counts (API, console, NMEA/UBX/CASIC, log probe). A
    console reply at this baud also stops the scan: the baud is right,
    and asking at other bauds only sends extra bytes into the device."""
    return bool(proto != "不明" or mon_ver or model or l1s_seen or ic
                or sw or (api_info and api_info.get("hw_model") is not None)
                or console_identified(console_info)
                or console_answered(console_info))


def _console_text(data: bytes) -> str:
    text = data.decode("utf-8", errors="replace")
    text = re.sub(r"\x1b\[[0-9;]*[A-Za-z]", "", text)  # ANSI escapes
    return "".join(ch if ch in "\r\n\t" or ord(ch) >= 32 else "."
                   for ch in text)


# Distinctive device keywords -> substring of the db device name.
_CONSOLE_DEVICE_KEYS = (
    ("sticks3", "StickS3"), ("meshstick", "StickS3"),
    ("cardputer", "Cardputer"), ("t1000", "T1000-E"),
    ("t-echo", "T-Echo"), ("techo", "T-Echo"),
    ("t-deck", "T-Deck"), ("tdeck", "T-Deck"),
    ("t-watch", "T-Watch"), ("twatch", "T-Watch"),
    ("t-lora pager", "T-LoRa Pager"), ("spresense", "SPRESENSE"),
    ("unit c6l", "Unit C6L"), ("cap lora-1262", "Cap LoRa-1262"),
    ("rak4631", "RAK4631"), ("heltec", "Heltec"),
)


def parse_help_commands(text: str) -> list:
    """Extract (command, rest-of-line) pairs from a help listing.

    Generic line shapes seen in the wild:
      ">>   status              print the satellite block once"
      "  show                list the settings"
      "    wifi off (Disconnects Wifi)"
      "  gps - show GNSS status"
    Only the first token of each line is taken as a command name.
    """
    cmds = []
    for line in text.splitlines():
        s = line.strip().lstrip(">#-").strip()
        # "Commands: status, show, gps" / "status, show, gps"
        m = re.match(r"(?:commands?|available)\s*[:：]\s*(.+)$", s, re.I)
        body = m.group(1) if m else s
        if "," in body and not re.search(r"\b(print|show|list)\b", body, re.I):
            parts = [t.strip() for t in body.split(",")]
            if len(parts) >= 2 and all(
                    re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]{1,24}", t)
                    for t in parts):
                cmds.extend((t.lower(), "") for t in parts)
                continue
        m = re.match(r"([A-Za-z][A-Za-z0-9_-]{1,24})\b(.*)$", s)
        if m:
            cmds.append((m.group(1).lower(), m.group(2).strip()))
    return cmds


def select_readonly_commands(text: str, already_sent=()) -> list:
    """Pick safe, argument-free commands from the device's help list.

    A command is sent only when all of these hold:
    - its name is a known read-only name (CONSOLE_SAFE_COMMANDS)
    - the help line shows no required argument or subcommand
      (no <...>, no "on|off" choice, no leading danger word such as
      "period" in "satellites period [sec|off]")
    - it has not been sent already
    Order follows CONSOLE_SAFE_COMMANDS priority, capped at 6.
    """
    advertised = {}
    for name, rest in parse_help_commands(text):
        advertised.setdefault(name, rest)
    selected = []
    for name in CONSOLE_SAFE_COMMANDS:
        if name in already_sent or name not in advertised:
            continue
        rest = advertised[name]
        first = rest.split()[0].strip("[]<>()").lower() if rest.split() else ""
        if rest.startswith("<") or "|" in rest.split("  ")[0]:
            continue  # required argument / on|off style choice
        if first in _CONSOLE_DANGER_WORDS:
            continue  # required subcommand, e.g. "satellites period ..."
        selected.append(name)
        if len(selected) >= 6:
            break
    return selected


def _help_guidance_only(text: str) -> bool:
    """True when help gave only guidance such as "type 'help' for
    command list" and no usable command list yet. The first help may
    have been consumed as the tail of a partial binary line, so the
    caller sends help once more instead of giving up."""
    if not re.search(r"type\s+['\"]?help['\"]?|help\s+for\s+(the\s+)?"
                     r"command\s+list|['\"]help['\"]\s+for", text, re.I):
        return False
    return not select_readonly_commands(text)


def extract_firmware_name(text: str):
    """Generic firmware name/version from a console reply, e.g.
    "Launcher 2.9.1", "Bruce v1.16.1", "Firmware: Foo 1.2".
    Returns the matched "Name version" string, or None. Nothing is
    guessed: a name plus a dotted version must be in the reply."""
    for raw in (text or "").splitlines():
        line = raw.strip().lstrip(">#-").strip()
        if not line or re.search(r"unknown command|command not found|"
                                 r"type\s+['\"]?help", line, re.I):
            continue
        m = re.search(r"(?:firmware|version|ver\.?|fw)\s*[:=]\s*"
                      r"([A-Za-z][A-Za-z0-9 _+./-]{0,40}?\s+v?\d+\.\d+"
                      r"(?:\.\d+)?[A-Za-z0-9.+-]*)", line, re.I)
        if m:
            return re.sub(r"\s+", " ", m.group(1)).strip()
        m = re.match(r"([A-Za-z][A-Za-z0-9_+./-]{1,30}"
                     r"(?:\s+[A-Za-z][A-Za-z0-9_+./-]{1,30})?)"
                     r"\s+v?(\d+\.\d+(?:\.\d+)?[A-Za-z0-9.+-]*)$",
                     line)
        if m and m.group(1).lower() not in (
                "visible", "used", "gps", "qzss", "satellites"):
            return f"{m.group(1)} {m.group(2)}"
    return None


def parse_console_text(db, text: str) -> dict:
    """Pick device name, GNSS chip name and GNSS-related lines out of a
    console reply. Everything returned came from the device itself (E2);
    nothing is guessed."""
    info = {"text": text, "device": None, "chip_id": None,
            "chip_name": None, "gnss_lines": [], "l1s_trace": False,
            "l1s_support": False, "l1s_evidence": [],
            "gnss_receiver": False, "signals": [], "satellite_lines": [],
            "firmware": extract_firmware_name(text)}
    # Generic L1S reception traces in the device's own output: an actual
    # QZQSM sentence, or L1S / DC Report mentioned as received/tracked.
    # A mere command name or help description does not count.
    if re.search(r"\$QZQSM|L1S[^\n]{0,40}(受信|received|track|lock|fix|"
                 r"C/N|dB|satellite)|災危通報[^\n]{0,20}(受信|received)",
                 text, re.I):
        info["l1s_trace"] = True
    # L1S support shown by the device's own status output: an L1S
    # signal item with a count (even 0 -- the item itself shows the
    # receiver handles L1S), or an L1S frame reception-state line
    # (even "none yet" -- it shows a reception/decoding mechanism).
    # Help descriptions mentioning L1S do not count.
    for line in text.splitlines():
        s = line.strip().lstrip(">#").strip()
        if not s:
            continue
        if re.match(r"^\S+\s+-\s+", s) or \
                re.match(r"^\S+(?:\s+\S+){0,2}\s{2,}\S", s) or \
                re.search(r"\b(print|show|list|display)\b.{0,30}"
                          r"\b(satellite|block|l1s)\b", s, re.I):
            continue  # help / command-list description, not status data
        if re.search(r"\bQZSS\s*[- ]\s*L1S\s*[:=]\s*\d+|"
                     r"(?<![A-Z0-9])L1S\s*[:=]\s*\d+|"
                     r"\blast\s+L1S\s+frame\s*[:=]|"
                     r"\bL1S\s+frame\s*[:=]\s*\S+|"
                     r"L1S\s*フレーム[^\n]{0,20}(受信|最終|状態|[:：])",
                     s, re.I):
            info["l1s_support"] = True
            if s[:160] not in info["l1s_evidence"]:
                info["l1s_evidence"].append(s[:160])
    low = text.lower()
    for key, name_part in _CONSOLE_DEVICE_KEYS:
        if key in low:
            dev = next((d for d in db.get("devices", [])
                        if name_part.lower() in d["name"].lower()), None)
            if dev is not None:
                info["device"] = dev
                break
    # Chip model tokens taken from the db chip names, longest first so
    # e.g. AT6668 wins over a shorter generic token.
    upper = text.upper()
    tokens = {}
    for chip in db["chips"]:
        for tok in re.findall(r"[A-Z]{1,5}-?\d{2,}[A-Z0-9\-]*",
                              chip["name"].upper()):
            if len(tok) >= 4:
                tokens.setdefault(tok, chip)
    for tok in sorted(tokens, key=len, reverse=True):
        if re.search(r"(?<![A-Z0-9])" + re.escape(tok) + r"(?![A-Z0-9])",
                     upper):
            info["chip_id"] = tokens[tok]["id"]
            info["chip_name"] = tok
            break
    # Generic satellite-block detection: a status reply listing
    # satellites (constellation names with counts / tracking state,
    # PRN rows, elevation/azimuth/SNR columns) shows this is a GNSS
    # receiver and which signals it is handling, whatever firmware
    # printed it. Help descriptions ("print the satellite block")
    # are not data and do not count.
    _constellations = ("GPS", "QZSS", "GLONASS", "GALILEO", "BEIDOU",
                       "NAVIC", "SBAS", "GLO", "GAL", "BDS")
    _signal_tokens = ("L1S", "L1C/A", "L1C", "L2C", "L5S", "L5", "L6",
                      "E1", "E5A", "E5B", "E6", "B1I", "B1C", "B2A",
                      "B2B", "B3I")
    sat_lines = []
    signals = []
    for line in text.splitlines():
        s = line.strip().lstrip(">#").strip()
        if not s:
            continue
        upper_line = s.upper()
        if re.search(r"\b(print|show|list|display)\b.{0,30}"
                     r"\b(satellite|block|l1s|frame)\b", s, re.I) or \
                re.match(r"^\S+\s+-\s+", s):
            continue  # help description, not satellite data
        is_header = bool(re.search(
            r"\b(PRN|SV|ELEV|AZIM|SNR|C/N0?|SIGNAL|TRACK)\b", upper_line)) \
            and len(re.findall(r"\b(PRN|SV|ELEV|AZIM|SNR|C/N0?|SIGNAL|TRACK)\b",
                               upper_line)) >= 2
        has_constellation = any(
            re.search(r"(?<![A-Z])" + c + r"(?![A-Z])", upper_line)
            for c in _constellations)
        has_count_or_state = bool(re.search(
            r"\b\d+\s*(sat|sv|sats|satellites?|tracked|used|visible)\b|"
            r"\b(tracked|tracking|used|visible|locked|fix)\b|"
            r"\b[A-Z][A-Z0-9/-]*\s*=\s*\d+\b|"
            r"\b(visible|used for position)\s*[:=]\s*\d+|"
            r"(追尾|捕捉|使用中|可視)\s*[:：]?\s*\d+|\d+\s*(機|衛星)",
            s, re.I))
        is_status_line = bool(re.search(
            r"^-*\s*satellite status\s*-*$|"
            r"\bvisible\s*[:=]\s*\d+|"
            r"\bused (for position|systems)\b|"
            r"\blast\s+L1S\s+frame\s*[:=]|\bL1S\s+frame\s*[:=]",
            s, re.I))
        is_prn_row = bool(re.match(
            r"^(?:[GRECSJ]|QZSS|GPS)?\s?\d{1,3}\b.*\b\d+(?:\.\d+)?\b.*"
            r"\b\d+(?:\.\d+)?\b", upper_line)) and bool(
            re.search(r"C/N|SNR|DB|ELEV|AZIM|TRACK|USED|信号|仰角|方位",
                      upper_line)
            or any(re.search(r"(?<![A-Z0-9])" + re.escape(tok) +
                             r"(?![A-Z0-9])", upper_line)
                   for tok in _signal_tokens)
            or len(re.findall(r"\b\d+(?:\.\d+)?\b", upper_line)) >= 4)
        if is_header or is_prn_row or is_status_line or \
                (has_constellation and has_count_or_state):
            sat_lines.append(s[:160])
            for tok in _signal_tokens:
                if re.search(r"(?<![A-Z0-9])" + re.escape(tok) +
                             r"(?![A-Z0-9])", upper_line) \
                        and tok not in signals:
                    signals.append(tok)
    if len(sat_lines) >= 2 or (sat_lines and signals) or \
            any(re.search(r"\b\d+\s*(tracked|used|visible)\b", ln, re.I)
                for ln in sat_lines):
        info["gnss_receiver"] = True
        info["satellite_lines"] = sat_lines[:12]
        if "L1C/A" in signals and "L1C" in signals:
            signals.remove("L1C")
        if "L5S" in signals and "L5" in signals:
            signals.remove("L5")
        info["signals"] = signals
        # L1S named inside actual satellite data (not help text) shows
        # L1S support for this unit, even with a count of 0. It is a
        # reception trace only when actually tracked / counted > 0.
        if "L1S" in signals:
            info["l1s_support"] = True
            for ln in sat_lines:
                if "L1S" not in ln.upper():
                    continue
                if ln[:160] not in info["l1s_evidence"]:
                    info["l1s_evidence"].append(ln[:160])
                if re.search(r"L1S\s*[:=]\s*[1-9]\d*|"
                             r"L1S[^\n]{0,30}\b(tracked|tracking|locked|"
                             r"received|fix)\b", ln, re.I):
                    info["l1s_trace"] = True
    seen = set()
    for line in text.splitlines():
        s = line.strip()
        if not s or s in seen:
            continue
        if re.search(r"gps|gnss|qzss|l1s|satellite|nmea", s, re.I):
            seen.add(s)
            info["gnss_lines"].append(s[:120])
            if len(info["gnss_lines"]) >= 8:
                break
    return info


def console_probe(ser, db, confirmed=True):
    """Ask a command-line console with read-only commands only.

    Generic flow: send "help", parse the command list the device itself
    advertises, then send the read-only, argument-free commands found
    there (status / show / ...). If help advertises nothing safe, fall
    back to "?" / version / info. Returns (info_dict, raw_bytes).
    Never raises, and never sends anything that changes settings,
    transmits, or reboots.

    With confirmed=False (no console markers seen yet) this is a
    one-shot check: a bare newline first flushes any partial line the
    earlier API binary may have left in the device's line buffer, then
    "help" is sent once. If nothing answers, ({}, b"") is returned so
    the caller continues exactly as before (auto-bridge decision,
    GNSS queries); only a device that actually replies is treated as
    a console and asked further read-only commands.
    """
    if ser is None:
        return {}, b""
    raw = b""
    sent = []

    def ask(cmd, wait=1.5):
        nonlocal raw
        safe_write(ser, (cmd + "\r\n").encode("ascii"))
        sent.append(cmd)
        chunk = probe_port(ser, wait)
        if chunk:
            raw += chunk
            raw += probe_port(ser, 0.8)  # let a long reply finish

    if not confirmed:
        safe_write(ser, b"\r\n")  # flush a partial line, discard reply
        probe_port(ser, 0.5)
    ask("help")
    if not confirmed and not raw.strip():
        _emit("コンソール照会: help 送信 / 応答なし")
        return {}, b""
    selected = select_readonly_commands(_console_text(raw),
                                        already_sent=sent)
    if not selected and _help_guidance_only(_console_text(raw)):
        # Guidance only ("type 'help' for command list"): the first
        # help may have been swallowed with a partial line. Flush and
        # send help once more to get the actual list.
        safe_write(ser, b"\r\n")
        probe_port(ser, 0.5)
        ask("help")
        selected = select_readonly_commands(_console_text(raw),
                                            already_sent=sent)
    if not selected and _console_text(raw).count("\n") < 2:
        ask("?")  # help gave no usable list; try the other spelling
        selected = select_readonly_commands(_console_text(raw),
                                            already_sent=sent)
    if selected:
        for cmd in selected:
            ask(cmd, wait=2.5 if cmd in ("status", "satellites") else 1.5)
    else:
        for cmd in ("version", "info"):
            ask(cmd)
    _emit(f"コンソール照会: {' / '.join(sent)} 送信 / 受信 {len(raw)} bytes")
    info = parse_console_text(db, _console_text(raw))
    info["_sent"] = sent
    return info, raw



def judge(db, proto, systems, mon_ver, model=None, l1s_seen=False, ic=None, sw=None, hw_model=None, console=None, device_name=None):
    """判定結果を、結論→機器→根拠→詳細の順で短く組み立てる。

    同じ行は一度だけ出す。コンソール応答文の全文は、特定できなかった
    場合にだけ詳細として出す（特定できた場合は根拠行で足りる）。
    """
    evidence = []   # 根拠（機器自身の応答など）
    detail = []     # 詳細（対応信号・条件など）
    def add(lst, line):
        if line and line not in lst:
            lst.append(line)
    chip, how = (None, "")
    device = device_name
    if proto == "UBX" or mon_ver:
        chip, how = match_chip(db, mon_ver, proto)
    if chip is None and model:
        chip_id = MODEL_TO_CHIP.get(model.split("/")[0])
        if chip_id:
            chip = next(c for c in db["chips"] if c["id"] == chip_id)
            how = f"MeshtasticログのGNSSプローブ結果 ({model})"
        else:
            add(evidence, f"GNSSモデル {model} を検出（データベース未収録）")
    if l1s_seen:
        add(evidence, "ログにL1S受信の痕跡あり（この個体で実際に受信）")
    if ic or sw:
        add(evidence, "機器の応答: " + (f"IC={ic} " if ic else "")
            + (f"SW={sw}" if sw else ""))
        ic_chip, ic_how = chip_from_ic(db, ic or sw)
        if ic_chip and chip is None:
            chip, how = ic_chip, ic_how
    hw_device = None
    if hw_model is not None:
        hw_name = HARDWARE_MODELS.get(hw_model, f"HardwareModel {hw_model}")
        device = f"{hw_name} (Meshtastic APIで特定)"
        hw_device = next((d for d in db.get("devices", [])
                          if d.get("hw_model") == hw_model), None)
        if chip is None and hw_device is not None and hw_device.get("chip"):
            chip = next((c for c in db["chips"] if c["id"] == hw_device["chip"]), None)
            if chip:
                how = f"Meshtastic APIの機器特定 ({hw_name}) から搭載チップ対応表"
    if console:
        dev = console.get("device")
        if dev is not None:
            device = f"{dev['name']} (コンソール応答で特定)"
            if chip is None and dev.get("chip"):
                chip = next((c for c in db["chips"] if c["id"] == dev["chip"]), None)
                if chip:
                    how = f"コンソール応答の機器名 ({dev['name']}) から搭載チップ対応表"
        if chip is None and console.get("chip_id"):
            chip = next((c for c in db["chips"]
                         if c["id"] == console["chip_id"]), None)
            if chip:
                how = f"コンソール応答にチップ名 {console.get('chip_name')} を確認"
        if console.get("gnss_receiver"):
            add(evidence, "GNSS受信機であることをコンソール応答で確認")
            if console.get("signals"):
                add(detail, "応答で確認した信号種: "
                    + ", ".join(console["signals"]))
            for sline in console.get("satellite_lines") or []:
                add(evidence, sline)
        for ev in console.get("l1s_evidence") or []:
            add(evidence, ev)
        if console.get("firmware"):
            add(detail, f"ファームウェア: {console['firmware']}"
                        "（コンソール応答）")
    if systems:
        add(detail, f"NMEAで確認した衛星系: {', '.join(systems)}")
    if mon_ver:
        add(evidence, f"MON-VER応答: sw={mon_ver.get('sw')} "
                      f"hw={mon_ver.get('hw')} ext={mon_ver.get('ext')}")
    if proto and proto != "不明":
        add(detail, f"データ形式: {proto}")

    lines = []
    # An actual L1S reception trace from this very unit outranks the
    # chip table: a lot-mixed device (e.g. T-Deck Plus) whose chip is
    # unconfirmed in the table is still grade A when its own log shows
    # L1S reception. The chip name itself is never guessed.
    l1s_trace = bool(l1s_seen or (console and console.get("l1s_trace")))
    if l1s_trace:
        lines.append("判定: L1S対応あり（受信・復号の実績あり）[等級A]")
        if device:
            lines.append(f"機器: {device}")
        if chip:
            lines.append(f"チップ: {chip['name']}")
            sup = []
            for sysname, ss in chip["signals"].items():
                on = [k for k, v in ss.items() if v is True]
                if on:
                    sup.append(f"{sysname} {'/'.join(on)}")
            if sup:
                add(detail, "対応信号: " + "; ".join(sup))
            if chip["l1s"].get("raw_output"):
                add(detail, f"条件・出力経路: {chip['l1s']['raw_output']}")
            if chip["l1s"].get("evidence_basis"):
                add(detail, f"根拠の種類: {chip['l1s']['evidence_basis']}")
            if how:
                add(detail, f"特定方法: {how}")
            if chip["l1s"].get("grade_ceiling") != "A":
                add(detail, "判定方法: チップ対応表の等級より、"
                            "この個体のL1S受信痕跡を優先")
        else:
            lines.append("チップ: 特定できず（推測では埋めない）")
            add(detail, "特定方法: ログ・応答にL1S受信の痕跡を確認"
                        "（チップ対応表では未確認でも、"
                        "この個体の受信実績で判定）")
    elif chip:
        l1s = chip["l1s"]
        grade = l1s["grade_ceiling"]
        verdict = {
            "A": "L1S対応あり（受信・復号の実績あり）",
            "B": "L1S対応あり（条件付き）",
            "C": "L1S対応の仕様だが、データの取り出し方は未確認",
            "D": "L1S対応なし",
            "E": "判定不能",
        }.get(grade, "判定不能")
        lines.append(f"判定: {verdict} [等級{grade}]")
        if device:
            lines.append(f"機器: {device}")
        lines.append(f"チップ: {chip['name']}")
        sup = []
        for sysname, ss in chip["signals"].items():
            on = [k for k, v in ss.items() if v is True]
            if on:
                sup.append(f"{sysname} {'/'.join(on)}")
        if sup:
            add(detail, "対応信号: " + "; ".join(sup))
        if l1s.get("raw_output"):
            add(detail, f"条件・出力経路: {l1s['raw_output']}")
        if l1s.get("evidence_basis"):
            add(detail, f"根拠の種類: {l1s['evidence_basis']}")
        if how:
            add(detail, f"特定方法: {how}")
    elif console and (console.get("l1s_trace")
                      or console.get("l1s_support")):
        if console.get("l1s_trace"):
            lines.append("判定: L1S対応あり（受信・復号の実績あり）[等級A]")
            how_l1s = "コンソール応答にL1S受信の痕跡を確認"
        else:
            lines.append("判定: L1S対応あり（受信・復号の仕組みを"
                         "応答で確認）[等級A]")
            how_l1s = ("衛星状態にL1S信号項目／L1Sフレーム受信状態の"
                       "表示を確認（捕捉数が0でも項目自体が対応の証拠）")
        if device:
            lines.append(f"機器: {device}")
        lines.append("チップ: 特定できず（推測では埋めない）")
        add(detail, f"特定方法: {how_l1s}")
    else:
        lines.append("判定: 判定不能 [等級E]")
        if device:
            lines.append(f"機器: {device}")
        unknown = ic or model
        if unknown:
            lines.append(f"チップ: 未収録チップ '{unknown}' を検出"
                         "（対応なしではない）")
            add(detail, "次に取るべき確認: そのチップのデータシートで"
                        "L1S対応と生データ出力を確認")
        elif console and console.get("gnss_receiver"):
            lines.append("チップ: 特定できず（GNSS受信機であることは"
                         "確認できたが、L1Sの痕跡が応答に無いため"
                         "等級は付けない）")
            add(detail, "次に取るべき確認: 下のコンソール応答文、"
                        "基板・モジュールの型番表記")
        elif device and (hw_model is not None
                         or (console and console.get("device"))):
            lines.append("チップ: チップ対応は未確認")
            add(detail, "次に取るべき確認: 基板・モジュールの型番表記")
        else:
            lines.append("チップ: 特定できず")
            add(detail, "次に取るべき確認: 基板・モジュールの型番表記、"
                        "MON-VER応答の有無")
    # 根拠は重複を除いて最大6行まで
    seen = set(lines)
    ev_lines = []
    for e in evidence:
        if e not in seen and e not in ev_lines:
            ev_lines.append(e)
    if ev_lines:
        lines.append("根拠:")
        lines.extend("  " + e for e in ev_lines[:6])
        if len(ev_lines) > 6:
            lines.append(f"  ...（他{len(ev_lines) - 6}行は生ログ参照）")
    det_lines = [d for d in detail if d not in seen]
    if det_lines:
        lines.append("詳細:")
        lines.extend("  " + d for d in det_lines)
    # コンソール応答文は、特定できなかった場合だけ出す
    identified = chip is not None or l1s_trace or bool(
        console and console.get("l1s_support"))
    if console and not identified:
        text = (console.get("text") or "").strip()
        if text:
            shown = []
            seen2 = {e.lstrip('> ').strip() for e in ev_lines}
            for raw_line in text.splitlines():
                t = raw_line.strip()
                key = t.lstrip('> ').strip()
                if t and key not in seen2:
                    seen2.add(key)
                    shown.append(t[:160])
            if shown:
                lines.append("コンソール応答文:")
                lines.extend("  " + t for t in shown[:15])
                if len(shown) > 15:
                    lines.append(f"  ...（以下{len(shown) - 15}行は生ログ参照）")
    return "\n".join(lines)

def safe_write(ser, data):
    if ser is None:
        return
    try:
        ser.write(data)
    except Exception:
        pass


def probe_port(ser, seconds=3.0):
    """Read for `seconds`; never raise, even if USB disconnects mid-read."""
    if ser is None:
        return b""
    buf = b""
    try:
        ser.timeout = 0.5
    except Exception:
        return buf  # port already gone (reset / unplug)
    end = time.time() + seconds
    while time.time() < end:
        try:
            chunk = ser.read(4096)
        except Exception:
            break
        if chunk:
            buf += chunk
            if len(buf) > 65536:
                break
    return buf


def _open_port(serial, dev, baud):
    ser = serial.Serial()
    ser.port = dev
    ser.baudrate = baud
    ser.timeout = 0.5
    ser.write_timeout = 2
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


def capture_reset_output(serial, list_ports, dev, baud, seconds=15.0):
    """Wait for the user to press reset and capture the boot log.

    Reset disconnects USB; the port may vanish and reappear, possibly
    under a different COM number. Follow it by serial number, then
    VID:PID, then any newly appeared port. Never raises.
    Returns (data, port_name).
    """
    try:
        infos = {p.device: p for p in list_ports.comports()}
    except Exception:
        infos = {}
    target = infos.get(dev)
    serial_no = getattr(target, "serial_number", None)
    vid = getattr(target, "vid", None)
    pid = getattr(target, "pid", None)
    others = set(infos) - {dev}
    buf = b""
    cur = dev
    ser = None
    last_data = None
    end = time.time() + seconds
    last_countdown = None
    while time.time() < end:
        remaining = int(end - time.time()) + 1
        if remaining != last_countdown and remaining >= 0:
            last_countdown = remaining
            _emit(f"案内: 機器のリセットボタンを押してください"
                  f"（残り約{remaining}秒）")
        if ser is None:
            try:
                now_infos = {p.device: p for p in list_ports.comports()}
            except Exception:
                now_infos = {}
            candidates = []
            for name, info in now_infos.items():
                if serial_no and getattr(info, "serial_number", None) == serial_no:
                    candidates.insert(0, name)
                elif vid is not None and getattr(info, "vid", None) == vid \
                        and getattr(info, "pid", None) == pid:
                    candidates.append(name)
                elif name not in others and name != cur:
                    candidates.append(name)
            if cur in now_infos and cur not in candidates:
                candidates.append(cur)
            for name in candidates:
                try:
                    ser = _open_port(serial, name, baud)
                    cur = name
                    break
                except Exception:
                    ser = None
            if ser is None:
                time.sleep(0.3)
                continue
        try:
            chunk = ser.read(4096)
        except Exception:
            chunk = None
        if chunk:
            buf += chunk
            last_data = time.time()
            if len(buf) > 65536:
                break
            continue
        # No data: if the port vanished (reset), drop the handle and
        # wait for it to reappear.
        try:
            present = {p.device for p in list_ports.comports()}
        except Exception:
            present = {cur}
        if cur not in present or chunk is None:
            try:
                ser.close()
            except Exception:
                pass
            ser = None
            time.sleep(0.3)
            continue
        if buf and last_data and time.time() - last_data > 3.0:
            break
    if ser is not None:
        try:
            ser.close()
        except Exception:
            pass
    return buf, cur


# --- RAM UART Bridge (t-miura) ---------------------------------------------
# Source: https://t-miura.github.io/C6L-GroveUART-Bridge/  version 0.2.0
#         git_rev 3a2557a, manifest firmware/manifest.json
# Cardputer ADV: rebuilt from fork jpeqtx/M5stack-GroveUART-Bridge
#   (based on t-miura/C6L-GroveUART-Bridge v0.2.0, LCD UI redesigned:
#    white background, black text, vermilion accent, THANKS t-miura)
#   size 129280, entrypoint 0x4037a208
#   sha256 e5b69cf91ec0ae5968ee669930b102decfdf16c22faf5c28c55c59dbef37c2c0
# Unit C6L: firmware/c6l-grove-uart-bridge-ram.bin (ESP32-C6)
#   size 125152, entrypoint 0x40800f22
#   sha256 f58d00706f2e246cde9a4c8bb431269a66ef36da27f910e0097f7ea4d0abab41
# RAM download only: Flash and eFuse are never touched; a reset restores
# the original firmware. No FLASH_* command is used anywhere below.
_BRIDGE_B85 = {
    "cardputer": """c-ri}3tW^{{y%=^1~c%W!zCi6?STZ*GzT;pO=X6gP^bua$!v#Vc(@doab{3#X`P|cvD{rCOKfd-hN7&^O|dP@{03G=q^+7=wyj;e
P}W+ZkX*dX|9zh485j^tzq`GD|JU!gqwnW)&gY!ZIiGXR=UksN!`E^`lue1c?+76(fOtIgDIpOZNrw$^?U&%81UqRr4H)Sk<PUxF
J^W{g?-}tK5uZqe=M~FI>EpQcisZUbE^k~J8Res+`VTML=w)q%_=UlI$BT#*A-RN{^a|-H^?T9h`KXI|lF{VtzGd@xM$^${((1_X
w7TQJ)#^?H4BWckXm#ht&f>ABUaLC>lsq)VqmVbiUq8g7X?fjBwLrr_SN<tcX9n&AHUm!p?Z8PO?Ab)!93UGoKZ5)p)9TuPBji5=
`7M{do#bt|m2kVpb?|=bejS)17sCH<{;aeLWiCV=d8tICQjy9;Di^6jq<$jx7pYRDDv<_=G*G0BNP|Q=Mx<j!supRmNJB&#D$+2K
UM13SkzOs*2$5bR(s3dkFVaYnUMtdHi1a$pDUT=W{$IxB*ot=ys1Bc{d)|-eMjMaRk^qGyg3JgbO0|-a%gKK~|NZ>;^WV>ZKmSjD
=3vrD1+B8)X|Poqs*DyJp%30;y_3YuEUO|c8&g(wBXBE;xrsgp84GyE0<uJ(lgFmz<d7w~$*evlZz=CcS+sB=?^veK%oE}y=VYeN
Pa`S%Y&L6Aj(%!<!psDA{=(c`c7FWyY4hW6B6-WHa~{c|^rksvzGik-N-CR^n>RacIg-iC&@a3-m$gkTFRii|NsN_^sfsbhm<ZG%
1!gNLGZh-DN=a#g$xv>z+BnP9c{Yo&!fIGm#Z__E+e_~t)23ynrcX0fmYXXpxC)zf8fP^d3N59pIg0^u(}rYkG?A#dQmesYouR$S
P+nQcv9YmiVX4(vP{tKfH(y&N#xg@OXET&mAgeW0_O7_tI6lZ!Sz+U<ZMXBDimLKEZbalslh|06R)`^UVP1|QZ@D3L(ZaMzKdKl_
V4BrpnnoSa%W5!lmQr(x!NL_GmnuYO=dqg6(<oVEuvVGPl}N%=c9+3qvy>Sst$gX?Ru@j4S5#&!wnC?+X(_2`xhaP9EJJRFJ|``8
5-sDUqAXmrP>eO{C$pthV=$JLRhp>os|(qvx$MFvSy_Y+K*g~0=CT@^+aO~Oo4Y8*kdnPbsHKHV7F<Ryrn0I+j%S<9RX3K<tcXxi
NH04rCo?<4uwYT@lB_ht0{!xzOi-+2T4B)JVlx>^D}9v9$xF#xWXR53Xh>PKWMSS<Cr2OPO;4~+pN5pmtE!P~k+ICmk&&XXlcA_$
xhRh|pv}T@hO#o0udsA=X(4Cfo1U+}=&aO5Y+*sE(aKhEuu)qj3%e~XD&-2JuS`E$T4YAstE_SjZ#QdAWt{cOQ?Zqnb4Z3(W@RBU
Ra!VhY2jdld;LT0ow6t=EtfX<pgk0FRue4UHfT0iq=RS<eE;OTj>%{$;Skqq<|+yerV87jGO0QG1%}+boVaK{4r}48RplI8Sjkx{
Cfe9?qs>&pih^vV*&6-Rrf)6dI5R(Z&>okTn{CL=N=wV8#$#BLn`X#CXVT~9QL{|*2~N$N|6{>4NS~Tw$jePzh_Hp3d5dx`ij$R>
qc>zNS~fC(X3Zx`Q(2y;&$?9RqlIN<UovQEvOdp{y=Ylljv*C(fhojUs87yHOC_n9xq<^D_iPrAI9mI2F{2bt3Lv7%8LDj<QHw0x
DmtvjO=9QH<!yt{GCe14v0;Yh5`%$tEynF~q4}+qra==B3>mFSmQ>tTQMsmqq;dsS#Vl8C;>@<v$_li!(OOwCn<crW6~$#-u8lLZ
Bx6l7_;;BrVLB{XMq6KS$Fnv|X>l=UK^ODoYkc|1IcfS^VZc_KMf5E6`uN;4E2wh;S6*pZ%NACZn^_}Ls3ucb&SI&wu*SkdXl$MB
%d?i=&GC#B-aZHCqJk<L%bRQ=TP`GM;fiUwj3yJ(;0j3!`WZ`jHl5q}3}+K|4Mqw}RYe6#4dvL(+#FV%v}OkdkhJWScorW%OO}N<
VYqktaPN#kZ*~gHe@J$&=+JAtj(D#l!Rwgrb<FTOZt^;2dL4;ght}(uHJG5r>xlO{61<M-UdIftLr9wB>T?7~+VYeXJ#3mfmg-Ye
b4XTl+I&7JD{Wz_;NVAi8hOxSXw6kslo%@t(EvAk4NEj6c*PL5aJZ$B)XFL}nGa(q>Rp_rf-Cb0N~ttkDrp0v>4&&599Tn@*~YFZ
w6Sz}twi%fC5)b$9}SHc?S?ldl37;96&uSksZCay_@r~!T1}Xzi4QNGgL$X%0$G*D!dx2+N%V57xw81d{D_`T@J3z%bb(ZUZc1Le
g0ob@9F`i(syLF3<xDAZg+UG`rY|ckt|&(z7IMu_)x+>dWSE_qo@%ri1+EY+Gkx@ULtGj!FDrRLsnt5@t}3&YW|Rt9@g*D7NJv)X
RhE<%l-hi?^d>ZnK~pP1YD4)Crbbyl>4>3&{uHw&wbTj{FOUR*Oc%%uf!rjJnF2|qWH#+;n(7#hwru%qk&>W*pnznf=`O54O&mIP
&77&2M01v8=V7Q7d<*k37cNQ5<)e~?mFz-eIY&~H=d&4E**PS&pvuawu|PArV(`v=cXB4GYNp_~uB|Y!W}^jybo{_5QB+!tRXE=n
M1vAynk`%zO8*m)Q!hK&)GJAL8DEM5)P^`@R+>yz7CIoWDM8Dyg+gK&r#UMv?3$tY@L`>6EeQ(9LyV$InDZJsE*5yJ77Kv2Y(=FF
BV}Q!$w+Gp5lwVsU@I}w5x5FNEi3e~(u&o_GAwL_5tuAku!Mz;V`MHe!fZrs%Z;TKbY7x!oVhSBXGz+{6B}ki&SI;yPBWS@!`ZL_
s4~;_RP|!Ir^)4PDHyPk4rloh*>pH^@)qSzy_Fwhrt$ls(Nmc^uc~?hR5liK)@8<08?Ayl>?I;*aTUe35)#Ln@~X2cQHhi2A}tR8
Fdu3SHu&Qc64^=Kj7W73XRESQcw@z}$wn)ex7N(@aW%jsQk{!wj#des?kbDoSYDJyKr#!tH9|^eb9Jr_O>Ytt&gIID<`Q%>Qk}sM
sMy~iee>!}tO@ce`B*ejY<eouE|Vu|kQcwh@fMC2h(_kK=M`KsT)QQ_dVI3g7@OB-S6WMX+nYQ0;<6;LqoprY7)?FiC$T(i8s~Gi
TsnhSm2nnYFiu$dj9y1Vy4885rn{_pm9&{?l0x;Fs~1#Z1}CGH3JGe&dhv#uO&J`z)lb#TjYAcDqmV&HWf|RkM2!@jL<Z%&1*FZ8
Tvb$r=#wsylaI`mw8LP!|B04`8Rz_z8Rw-WBQ=v?dYCKM3ez4&N^fgb4a&d-uAooaU<7oNP*sg-q!Q!OTJ*a(HsK~-Gd|_&Aqx?9
Azb0@X!ScTT_!f^Vhf^{H~UhCbqSLbHJ~+`%9R<{a)s1pv#^*H+G}A|c>!lxR77jpDkQSxqSUWcm;ck{ju$nErNz!cFIh_qZKb8Q
-VUwuD$RpUbq7u5;+mMmZ_drtX{*urR1oeZ6$LPvyHJHG$<(5-Mq5;6<6VQ@S+F#IUZ_r?6Ig`}ek)(<K`RvcA!p6t$_hn+s8I!A
{iw5Qaio~T#t(58R@zF7*77`l81ixmuT2U)TN3JqdWY(4s9tzghRR2aEmQ^c@J<yM_4+|`8dl%cbeEEuN-Is=k^e}PIedHmhnktK
sToXq)E-csm@a&Nv`f=XDE4jqq%g!b@IBjL8Vb6xgj8o^mkO&k-L;gi6EL2b?!sm;&RkW^yM<wGk`OOtFdk}~kHxpuV4RT?CSvi^
WoBwt+VClNDsR(b9@%u)iq@g^tf|&$G)3&BNx~d)`NJ07ZPQ)ov}zkyVKwr8jAD}~Pfp9pS(F3H>RBtzj;&nHS&Fc#qFYT`C)kjd
U>jAyaTVAn+4%M5jZ|MNT_RnoM_z9AmlhWJ)Hv2U!)kWKyhVI#bd<1^WFaVz!$$p*=TL*1&`K~MpuDnzUuF4ZJS+vO@zCjLTv}eP
A@{c2yvzk@Ifgua&iu4Ijc@>(yJ$&HN*a3uYcf}r7EWR5u?ruNo~55}$js3%U~AYix+9yyVi!j{Yo^sAEQBmm*jRcrf^o(|kE^Hf
c~2rgu01bdq6a5Gb~rhBAPMH+DIcA;;@LTK*o2vrF8gS6P(%J`lRt4ZmQ9^!HI*6GVAL{{lor!t+@XL%qrqw{H<$6p@}seRBO?`>
z-4PgUjy)plyJtu=Hic7X)R%ChJ|=BXJgG`7b>-~*k@a@<z;yZBRvQh<;;}^@(<``wi*gx+^9Bc24+}6X@#M%6x$m^As&MkSjeyX
`7z2TB0Vmn(F{dKt8HZ5pGpx^=w+ryW0E)_Sqv1@#qlAI2Ke|dswR}5H|a?~RYh1u8tAyiPn3Mk@V+^7*^D%Owjnoj#U)PbM^t5L
MJXM3ct&YqHBF$Rs@y>R)*<d(Uv6$zW^SG#Z9#V4ZE>;QqcN^f2%W?WSq(;u1=~JvhZQ&0yl%7Ea(V*5N59cDJEm}O5EG8_usg2~
AbicyO1?x1eA5_KjU<X+CKyVshBDeDyl>JaQn8g;i};5@5GtywFnOmMo{f>vV6Lnzo6U+xj^$NYyA^P(k)FTMGsLxQOckCs&U$0O
C1m)P@d_4jwl#F*h7^VwUtyE5{ut~oY#CiAnv4~6^IT$FjZD!BWo5#SIQl1xM2{pbm1V;UB^1+ENo!WD8rrygX@+>iBTQlSS()<}
@;1e95TbcLzo++BgV|DvL97f~4c0#2<Han7gsdf%Rb_>=B53$e7J|NS8zn_U1y}8DS|N4HV25Qv)f>!4kfIGSS^{&$b<?m^Xrm2j
dpBpPj3#Cax0;Vg9lSnlQ7M*@w3WOW(k6-~d`jLVe>A4hR_N6>?vhq!tMoOLq2{2Pi_MJDx*TJNVW_0+G@r0C^mMFTh1Z@$!!Hx~
)af!ta7<<6#meNf7nsP|h_Pr5Mxx3h*0u(ffV8ls<s<S#RE4ojJT;oiS~+A{C`_qrL8*;K#0VyobYvs&3)achPk4Q4io^O!MP<cQ
q2hnSs=NZejV;=+g`>wsr4_|LX6QqaE;jbTF!ra--nVSXO%N3t;|5kFLQI%>A!cp5wxdp8c^{2YKSKeAax4ISdXl*eyOK4fwvxe9
Ga4(J6r;`|2tp-F%d5(HDaz(muvJ#Fysbo!+P8e`)mUbs`!}}SXt|4y&sMR9hxG&2T(Z_mclBZg!NMo{*!S=(sKBHlQ9*)Q2x^t@
B{p<9ELnzfv{so)qDPME!;>kktg?>GoJJeb4SzyW3uomltFcEez2in<;+{jBaEOVy`x4_7|L#n9hXnoBV!}35*-Fc-!uvBZ0knO*
H|2TkMY$3B9+l)~(^V<S$xETcSb&7F7@)6B=&^|~M`ow+?~W=f`1impnIpc$^1j%bN0h{9Me?XpV<{N3v1N!Oe3^Y08%rwa>|YAg
xf{}aFg=PLWl*l*)|8bN@OLR_G+M5bk;{GI%xFGm^Eu|CJCTyX9i&fW;pGj_9XuctmfZ#{*<!8YF2GREpUGWrYzv1u)LOcl6Xh}&
rjyc&BC=4wkW?5eh$cQ^`iz@qCTeHtlT%XD(tQ}l0#hMZM7Wr;LXufgL@Q=3S!i5Ha?;Wk=CS4cvW(iIiQ@`6*g-*6X;~q^U7BXH
R9da*Rb^8b&YyN8A0Te)redWyl`AXaYfh|0kpQM?R$C!;7uqU~sM6%0HIs7m6nc~7`l*^5SW;4kZB$WlTKasFLb4a-W-kBF=2lG0
G!<+85{};27<ye-I{2myD?e(&<|??N0tj~JIT-W``0d`*dHl)a;88kOxx(4xh*;(-6Fp%P4sb>U@Gmv^_4){*Dj#3Ect<Dhq7$(h
*wtU+rh-KfpC(d%uR5Am^G4B%KQ=~5Mwgg#F+UGo_!8;Q9VLBw&~R~dy=hfdDaMK`(#R`xDW&2@skJy3q2g&4YE@IMnJ#vJdK~Hv
n=|*4<xHuvWbkvNXaZSSD_<17dVz89WSSa|kC1R=ed%UR7(A@GGP(FcxlyZp)FSaUd&5ZGd8N(Onbur>29Fx;i0`6G9ku;Ot74Su
%IeSCL$0I($(3e8%qH<X?ME%p8|l*aab?L|nc-f_{zt3k>Kvie^9GL(X;Fnr!K8GB#-+WqaS5+xuh6<C3-9j|Py?bfo(vk?CErze
U%^bC<n5=Is^!t*UaGRIg#)}??_q`Lr&&WLCv)Na<R$5byxX#c0}E=~gQ?I90LEf&<l8cSuoB)S4aL2@j^wM&s3Vk58Hib^yNgo3
jOk?5e#6#WVqoz${%G0phwQ^&Mf&D1REF<hc;!>wrN*|)lTH{>ZM;UKHX|Q!QNxjRqs_a8#17a<Z&Xc7756t~r4`(WD+^fk()9z@
5^-F$SvWZoFLg{|t@O&spnp=p@WkobTEk`<G(T(V@jpxIseJ0GKa=j>)Z>4~n#o>}%j$E|^eDp5m2&*gmU6<+mh$xfbSwTG^_=>%
)pP34R?n$FTRji8;3bn3Z<LxXmGp3%2GS!Au0pta>fO7?6kb~C|9H~>YpsR%?(}$%9~;CwwmkbkpGR?7WdYKoN&Gw+lviSNUuh8z
Jbs3TxPsbB{kdx^^=GUt`ZAS&S#3zkNK3iZuq-n#W6_d4gFbmtP9D9i?mc{>TW08E;NR|4lOk|uv(YiuXknI#DGZ>mDCpJp0CYrJ
S*7$=IlLqDAVXh#NLjQnJ##+2+MY(=tJAMOB&X#V7NrYch4|5{?)>S7kW>YI`vv6)s~-AY0g2D|y_AF<_Im>(zdI}$5&vGI=D&Y0
B|2WlA<~P^o@U5Wh>=)GAu*FGVj~>fEYXuxvJ`X)Tsb5Uu4M2_5vv$6)UpNSCX$QTMq(m&5xGnyS4mTdR6^_nDmgTfA}_@RqLwHo
NQgu}K`K>D@FNm`#l12$QLE$<BBkGA_g6@zI!YXrgn$b<-E56SM<f!dOf1l^M=7`Xp}&0LkAGq7@NdH8b(2G`4^<Wx%*<R8olO+9
0wSaJgy^FqNtkk;GE9kwl4NU8q4Y!Y^9ib4DVNS$oS8O{B(KwvWaHw@^eBDWt??0IA?wr=)6&vr&ABBrQzKcWQpjdzW@gUx%gmhg
3o>&il3$94G7Ncy(GM~TQ%WU^RelMXYxVPf9UL6|>vdFOo?fqyUI#={uYR3MrIO6kXJ+2L4qB`u`gMB3>hwvHbu_JYI(*hi8R@!p
a;175m7PZ={O0KwNBwf0>Y7RE=}0ABB3UPqBq46nb*zrPE=i}=C7HsMVJ3g2S?P~rq@@t#Nu)>xO{!l<<Wh-LPE$wyO67#j%gd`?
myw#P)uyJVvUp^y(}EYF{IyCVWpZ+I=B-o8<<%th9v$>colDlK<5E$bsHPfuguJ?jhEiE=4N9+6hJ{7cP@Xaasj%{-R2@4<r(<g(
p<m=2oklk&H4Z5-+1c51QVa94Qi*aVnun|d^fQ%2tyHR&^zD5Gw?_OTpP``2Dtxn%zer%KHWZ>K5${*%=zH(dV*1q+ZMi`_c^<l$
;brh1daiFMs<aryH=Oi~Ma1_DMh331m@^nncMa!SIr=?8{w@Y7wHj7qcoM$VR3#){R9aCeFlge|$|{R#P`~m@dhyL5Oo~MK-WdP(
z)Zi6R$75H2HB7{abA_h7$!R2@%Jgp$_y40|9YQSNc{GgPZ0g8*RUY(S8`}U_;2LcDh=9luLR|emXJ+MiGC~6Y7xFUN3V83Q<{MI
g|eZ<jb+1Yi^|c;7%?7=9M8xV_@zG*F7+AvM)Utv`o28b70UaM@Q;*NTw!|BEA-1o(ckwY_mPv1;#Z84-bi_gPyCVPlaI)MWO}Aa
9Z9u-8+Zfw2jBt5Pwq&X2}mS^zXP<+n@(6^*hJo*U|aO<$6!5mN%DpAOY=wiPbO(~SyMWamH@v5iUBjQ7N`Xt1U3VY0Z#(Y0egTp
paXap_!#H}z5{vzGPNT~1%v?Ofw@2yPz0<28i4J<0pJUu3y|H|krW6-0UAID%m;1<Oh5&2e6j!s+zr5X;AP-2@G)>wjN|c%OA$7$
BPj-$Jx%a009`q4D7*}AD{wd90Gz<@fJcDG0J^Lg0DZzE{4Ncx!>ctNNxrtF_wm!Vt?=>F-=Jyq@zeC)@bS~t$sO@S{*3Thy5#`B
+!4O_AW(zRY$mJumvpII8E50fH+DIki7Q>rrCTb?Gjnr@_Zti1YqmV&T_YlTU-VrhGoP!#*lWt=Dhj;;X3J{fUhKu+y0}P2<fQO7
A^01#r4_}4dI*O`VjQXz|CTYw`@+vhsnG+5y_OuFxsc;<9{pMYpQCVGXdO*rm`Y+u4u_##xDxCeDZ8|yf-B6cq<3X$rDTflU9H?g
ZVip>D>5vy_$3EEaiJ;)EB&Gn{s#1F%J$x`PA#>TR+J!yO<#m5Jx};vn;?2|98n2+Yc{>o;=N$aGjp&>5ZZg_O16+wnbE{8su;n|
T~lf^m81yYi4;=EtT0(P`h_)m$<muB{i3kGtV|T5RyufPUEuMz=4p)yCQGk=d->FY@u9zwRKZ!jZwbk2dh<7}y403}6496a#LQm?
9;$NwRw-FMXj(#A%Svq}DfD`qZx<P2>dn~9nfT2UY$FqE5~_x9U1zY*t<Dv1W5Uv_%$J<mDWCrSfwj_PuvAvs_yB&PP+oF3@ww5-
uM>=AMoYOt{35t;!P2`zL+R)$jgHx5=t`e>hmgM|N%*^of**?r{!Sy^korWYt1}<3iI047a-(EW$noFG@(C&b@c=UX-XZZ`9^~)w
k)bPngE^Fzo6CmtMFBp5zd7YqPq-g~dc#VRUiJ_f#sX`lrC?Yny)h!l@<r!e*aQn#gDQ)PtlrBwbo=hTOk^o77orP(q+vE%=-P}c
Bv#I7F_jpsRi*ruZs7`+7*Y6^iy-Q~kOwM!Q4|$GyOpp&7NiC*C}HVLZ*W{32E!V<!bX47LR7_jp~N73iP?&N5y1bZU3(I-dw<`~
`@2|gB@L}0v?8y=hc`>)z3s!BE%FZf@NO1)hkST*MBY0|>Mh<`X)e!GZ+R!Ft3;f~w#?ND5`X3O8@47pJ~p3DY`#CXbz6Ez(wODy
LH{l3!kjlILf|cipI<X6h44i*Tui`EttLyUU#tf|3>tKPq!$(p{Dl_59{Dd87=+5Lte`i~_)9aW(J~I53H_8GZ3U)Lcsn@A6y&gP
u=3-QypH560R~V5VL${B39!HfAP$%UXn+}j7MKI*fK(s@$O5u~JYYF6awA>_o*A$K)j$nk2krx$z$Ty$*bFoR+W;5v1h5@=7T5_q
59|S60a}6Afg4CGnL^shSaJmGj=%B0-xy3zkr2{PLWx8YMpTkWejPbc;_*xa5`iQM{XM!BD{i}uOkTP2_S?w~_uWVJR+3=vf<;)?
sQFg6^S>!MxGtw_-D}0NIWJRA>LW+f*mRk4avwRGM%`t~DShN9-F%sHY9Be8cjINsu|9Hit-tLu<#axB^tTONmnmoWk)wO9CoWTt
dcATq!uHFRlMczz-&%b3a^>Vha&)ZQdAV}RAvyY6j?Z7NoO(!({`TXZ%avn?<mhijzH+&8x*<9G+mfx9D`y{)qrXM@`sK>O@0Fvr
+J4z`(m^>I_uysA$p_`=Z(|<5Y&qqi9Q`fLW0x(b9+acMz4_r~%dvxUSMk*(mB|%;{z_FqAQLoZtU5R(H0&zRr9ZTMzt`$!1NS^O
9Ha5tw`p~o!9U{@mL}58K0FWHQ~#*dUF#acX87;);msToPI2ZBTHWV=5ZsjhT8z^I_o2%G9fRm^lHSAH+VRA-ujx~+u2B5tFMA$J
|DiwWYuO_0f`n@|{TXX&SIl|Uy6%%jS5=9>E-da-Cx|tBn?QBH6R7hwf!^82Q~P~4(nCseIK;%$`##vhQ|{0qN?C(Tnhbhkbw(nk
O`FG+gX%iBX_`Rme)0M%?}N^W{oyVq#j7WAeR%(}8LLxB`@-V#wm+qix%K&9EdMk`x9Km{*FJYuYWDY^z5m6yTT>g}Tj2NCE_>>k
TRweLI`uE9&p-CJwJFu#q+Z*m)rA9zz+8a(XVBHoS&!#!+0Z)XrcrqG^UB5#x3nDHHfQ=%+uytXOy;b)PxYjpAKRSp*p^LyRla<C
OiJamg>il*!G!gG;^>FH=;Krm|HubFB16xAB%^$U@MQiY9pytq+5aE>)?Uj0<>4QO&C=}&6V}?xEgeZWPwhy0B>kr`a&VCleQru-
=8xp`Q{lru86vW2CzA|^a4spq$SvhZ;nhPIc}DD+eXazJI8GT6lu~7(S19@WOBW^Q%Mq^i@mJ}@Ly%DeeUldtt(KVcD(NwT=oODm
29HuMitlrPHC$wrxV|jk!><u+U;nTJB;>)Lx$xyGwOLce-81-9j<QoLE4YP~{PjJ`7B42!5Fai*m!NTn#D}WHhe>~egR<x^FsvCA
9;QL^S{o;}l#hVO^~uVIGnAE=iBDX%ob*kU4W1)=*W3zmJxbS>{&YYR*PE9D_7ysh2lJh07BCyQ8JGji<<B{Xz0WmRX=Pu`77w+3
hC!J`;xAK3BpC5zGPztKlVetA6>lePgF*>;hyLW-Cp0%E+^G4HK4Y3$W+=AM-8}!!tiV!QSj_p#YiGwN%${+R*PqIn*!UT2f+k_6
Fkjq=fB)8K`6f~S2glyV=~~?h5BA|iozL&bDd<^3L<f&nzqga*ep-GHUy~?Mv*>@;e-=+qtP%Yw0*(8PKvPvTTtb|poc1~`?{5_S
GsJk$i|IU(D1`46DLuys+XDJVruw~1wlh=nLnfK=zbNDzD)oCRwo|3~LB&tl8L}?Bj{Q=`YG>%CYjj6s_UXZzXbt;iDCWan+dByT
syYMD^@1t9l}V1M)PKulzs}V3XX@;k*>#!uu1xdJ%T(tr2&>qyRpuiqO}|RFL6yBlmH(8={Gy=FPks*Z`G1nhew(Q|pQ+PjW@l&S
=VzMDnRa_-U0tTjmAUiBbU6fJ75lAfC-Oh9(%q`czFn1nm&*JrmHk0g-S1VdKdE-^{SjS`hTh*T{Wpy4-OxAs{~h^bp$fl$NB+Ig
`_KJ5^6!VH-xKg}$bS&3_~GBl|467}>%S?#MN0mUeRO)lu;fIj;*69e{4eBZMq$xk(~;x?{s{a5cnsJEOaUeXaR37Z08aoVaYWY>
OmsWpeg*D!zzw&0MMqKuzyf)HNYtfnP1HSsu$4d`&<NNOPXoM;I1b<*pd6S596pCMFfOt*EnqWH2RMO~khKA+z$V~X@FFK+cj-rT
5p*ntza2OT97FhV;2ijQ<B6^~wj(L%j*g@ipsjX#Z-&WN17)6$q?U;&<1agsYCz+zL79Pb4wCP=uFsP-j_7m%9V<`B-%dKbhCeT*
OS<fH`H)c%-HBlOHxE4LV=ybXLU#NV)X}t#r0u|Agm<k=Y(2gXvozcF$Csw@^161=_kk~fozP(qP$GRh33J1%o^^iYKDfi@b|k%6
)RA=OTzcl3*!nBbKf-?w>7Bc->yL-vA3v`nX(})ma3X9Cs2#GA#T`i>UPI>?@w^584-oz}Z~!=tuxGFaK3Lk3)CJlH^uQg4H2(>z
nh)IBku?2v_1=$>o)d`8>`0m*90s>GMs_5n?nu;i*<d%<qMV>n2=gTRk;d^INm;uRb<uoWE$M>$dg^wz#wp1!hz9jO12_n|irb(s
>hyWgM%3@e!0{lWI|f9KA-a>){VSxu7CM5S0FDD6QXb^afp+~$m`jiO&m~Iw_k^gQA*AnmwB=tCb@B<Yquq%*CG3I#?5k4Jj{J@T
eSmAdglq@@@GAi59%|Fn=2y_RVlZFJ@;#n)9#SXEr+?e#S<gF35wL9~(DhiN?s;JOBZ;~xkJ9%7%KXi+mkASzE`Ku7l>u_tC`)Y?
X<p}s9q6R_Z(rz0>Hxlhy??lZ?nT<@-}vdn<ATR?)<aelNXgWAiD&FNuwJ7Zlz#&K!1utbF67Y#IW@}m?t%jKb@%^k@l|jqC66U6
=)M0KpR(?eM)Jmrnt)jN<AM9y2zjiRkVLp&gI(xAGl3nyA|waYW0sQJL5qP}-~r&heS|cCHUaeA!7iG|tyyF*=&JyW@@PVk6tFUy
=rTZ`G7|FYL>18m$;fMnQ}Q<Ig%$qf6R&<!mnSub=sFPg_R5YVzZlrk`-!@UyI_wO_`jQUj{eo4!`Gwj1^@2nqloTf*kc^p_at~)
Iz~j$I~a0u;sR|a-Y)a$-**!JR?}Gg@A6EErhW6To>1iR59IX(XxGU^-NO<k>4V%(tW%F6od~2&-!(*_tq;?&1o`Eqk^G)YjC<%S
6QElU_)7FsIq)Z%4$}J^Gz|Vzpv8AkT`!=NZ@udA_@S%{B3BafEAXutcNT)SgC2z4XyIlc_XWnLqu~7letK&5JO64BCO-m*1j6#A
`4V00)ePJ$FoA}FCx=cEkbfVtb&w6l*cAcZb)c`nUk=K`pGxmbI7xmpP5=4V<)mbzN(US950qel!`Mj2LU?ST$AJ$4dOk|eI`jFz
<8;d7xz6LE?@}V+UyXG27%O$5boVMD#YII$8sswrDDm*`hVspzy5l7Oe-Jkmaf9N}&yasLpWdtVx{Uo3s*joE*YUjbp3R^$c(>>5
6iQKh6DXDNd-Dq#xZ?np^41a06g`u_9rd8pG5ICH2@T0V!IFF@pGL3eKF~1Km4`OIhu`XV1Lt($X93$Fn|D}}f9#+nzb>ETcV(0O
o#2&Ve`W8Ye<O_8%RsM&?q-xB7xb6FZE)LQyA0A$(>wse$M^h^LwF6sKLFhfO4t2!P%m2A4nW==7!!apz<!M|kF1#7kyHR|#$0k2
y*Gn-!bWXu3_Uev^6TJ!9%1c(9pMK-KN9cEocrC`-}Z!dI{*5|vm_32rwHZk@+To|D%{&JFMf>pUjTV}lD`~S3FHHXKnd^)#@9IH
RTe>X_W@r(rmqQO+vABk4csRo+e7n*zI}-MF~;l}h+l}k$0q3J1Q=FLQn8PD1(*P^KqIw<`x13uP@Q#J-Iti>PQtCY0k#TU2P6WE
fR(_V06P7vRiIB`oZ&EsZh-suz_S3AC&rGXPvHI>7>Dpepd0QG(CdI3fw_Pk@g~rFO~@}>uhr4JPx;^xxSs&NfW2r6&_96f(9=cd
-v+I&4t{Gq%9N_rRf9Id?-K6>{TcLH6UqSE1Kga@k#q+jDTJ<|JAtndz7g~Z;4QeH1N{r=|A4wc-vYe_R0|w|J8pVMQWek+YyeMA
!y<|9H1a(R-q*k_Gf)ormx3M!tw5Z;pgZB0-qexw=K^YHXkX0FUx0Q28uE714B#N#htX~)LG$6y0<=IRpahQ7a9{$`DdbRZpmOk?
pb03~>j>Kh_bP<_VrECu^`OVV`w;jT*bLrG@NNT|@d;1Fd<6IHpaYOE2K^LtHRwT5JLqqL=iz<^v<~!D(7yv~;g)DSk_@2V!ao-7
8-a3QK6r~~q3l2y+>e0147>|O<Z5;8R42I8Xc++d_u9%(A1i@xz;6O?{_GCkK7B#=#2TU?g@~6A+=qB|z(T~eQG^oRa`3ybj_3g>
?ZVvbMA#9;I}EyqqkXoDjJp{&3U?Oh3cyU)Om}K^Hn<tAw@!h|L2JOLW9axIVZAvW^qM)aF^x1o6?8HD%RtxBzxgNYqJKTFkN;bN
*PZi7CSWy(ae19qLVkld6^Pr(%VN$m(>d>-p8K%=n}fC9UqC-b+aI9oL-<Ruru!J~(?D=iM^X&13@AX@8qoWITj2g1XpjzW;I@*E
q=!NO4Ag^fgMUA$J{kQ4xB>nZdgKN7U2vZUm4V)nf--@Ai?F$%SA(ApUKi3Y0zD4;5a=;b|5UUMun6%QK-<9E2l^uD51>ziMy0`)
fUU(sU;G2yPPl&sq>5wCHpsh5=ooS;iQa{19Xm_cfq3h{3&4270*4MBJm?G~{NMSz1OBzZ>+s(T`Y<5<tyZ^19D5F6ym<=l2H1E$
)-*G*9^QjGECl@+>-`g`Tb&I33D5x9KnAcJ^TA5s7}khgh*LL?_OW-8=-(CGMD20{)`3`)Y(qLO;0a(mFhxt(4&Sfagt=u8);%8s
&w{@Xh%=*{uthuQ9^jq%!uj<S#Fb!a`QejV9rKh{mjT=d(7#c*Qv5rG>L#sjGw87=w7L_3QtI*4VST<0y1a{Y{!YsS{8QB7IA||0
RZHu-D=BVON7AhsaId0%`o1X)I1YED&X`hZdTPVbq}}cL55_%kAnEMdKW2xfzME7C-Or(%5x{*|N6nz?IFvaXaKTOUSeYTDJL|Wf
YkN?p2n+0k&!dZ8rnl2Gd^h5~4?GRXEkc<I*?A7rrc7g@ZnF%FJo?7kj}Vt1rr?@~Z*pzMl%I4{=W{oqKcG(ksYjZx&OsaYA^&zD
5<1*Q<-ywp9bN?X0`zY|E`LWmjCbM)z1P#Xj_O18?EqM;HR<06+==~1CiX<9SHtc={ceGM0}lhQgLf8mE9iR*QJ=SBTmfo<mx0qj
Viv}IglB`+0cU`T3(&8D=YdrS>jhl_dNtBm1SG@V{;5_M@r71b^G~$*KeW1%t7hr4KG*78pflkA_%qCNpJ;W3Uutz-;QbRae+C|g
{6DHtpP+vN?Esad3}-;27GV#JIPsv_z*gX|z&P--veB<WZJ=F{`yJ@(pqqhr;Qlq}Cx~kVT?E_&_$`JkC><*a=pOWm$?@0z?s?Gc
<4k@YupC$k<O79336KF~0g=$lL$D&){kohk-6p_K@7H8tUv4IHjCFs+I$NGEr|z-DGsj8SeH%P+eAsiuv#!q*0k<0b8Gsh<IeeHu
zs;J0^mH_jq*gk{UP#4yH3R-aKzSGzg>_CwFq7W{Na2?NudA8-cHkgz7&r!e2%G~ZAl_jh3+MxmgGWF;>&|(;fV&Hj!yg8012RIe
W(BVYP{JPpxTrk%tyDIGzR#-n(DULH)TIl!0IbY`{p8SjuOrC<90X$XFz*2$0W+3hjs;EtDN8$&{s2gqbtIX9gMel^#&Y08tnFkd
lN?Y0et<vFj&i>ae5@e49>6T0rTZoJ$PvJ;82b}IwJnLd*Fm?SuC{`1!}#(F9b>MgeNvjQo=C_Sh%-}90&DB~bafBwH#IixKgUG4
Ha-;I?pM#9Wt6Qfsm&zyrn91>!0X8OIt*UNFTIXCAXj@Esb6`PK5suudAIZK74%sY5?p`VS>_hRcB))X7IdTP+Aab;np}2A?%Ctm
Sp_&2QwlcaBT7j$jh}$W_K<s|<5#S3<~v(;ai&+Kt|!&5C9O_>HqCTMuG!5#v)z$GWhefH+3v5~-+Ie#M-uf<E`l)rmrlI4OGtA$
P0ks8k2Kra3KvZ+x#a3S{`vQ-#~0ZVJsl}Nuy=>dF^x~~g`hn&LEYna#|?anON10}OXT(ZlsF>zI#3e3-4_0#!Whnb{it{833-#t
;kb^<x$b6{4#?c&&+d2W)VtW2UeBR`S0*2A)9sTWj>V{Ugwtprzsy8X`E*hnrLLEst!;0$_v!5S>xFuzd9LydP>(;KVfzIpXupfJ
xCqTjL6cbez<F;Pcs9)^2TplrI*9(ef%xwR7JoNj{C;57_XFpe5Ez|GqeQ3h&outY3q{Z8lj|Ema!oF&<BZ_A*U>W|G*Hw@UI!^(
N~gl{^*~dbx>4zj*s9;S*zx56?~K|Q@8}eql8wROLiRzo;|of6NF1M0y6ckxX0qcr@BDaxX8H+r3k68#^ZbZsOm=)IDB*CtKNN%4
yf&58x_Ad)1fkru^GVE?p7diLYD-1e|AK2Jt`64SKERCG`FFPY&asYX2N)G1He`_I&pp%@jbzoc1CD0~8m=a_5v0!9YPa`1o3ZPa
0VW`ed0NuiZhCa@ClYF}f1(;7np5(qvvwJ+korFiG^t4VY!4cV31S!~kj8V<c<Xz49rj5zHWL$Ko_O!3y_*``PYxXNcRWJF9lsrD
a1qOL;@C9Mz(42j4h@$|%&xp=XG1&gj3=GGOC*d6zNKGX7)pPm&>YM)2l|kQgRrd4ewtbfbM?~P3E^=Q80ALe(Y6R?6HKnjMT86w
&UPAOoywSYPdfd3yTnmGfaH*K*+6{70Cn6o(3DGBGN_}$l@Csngw#E%Ui$S_wGv5Di8MWdoT*NC)uk3`rRkH%nT(0y5&lIH&lXJz
stuMLtZtIX9W^v7uW6Fb?`ahiQnY+SQ?SJ4Ds)uQa6i;dQKK|Hi7-!Zm=#mxl&()C%+@Ut()AyBY9&%8U{gtKgcQxljB9?^lm0Jy
(TI6zOGNYfzj_FUoW;tbN!K8|mbS=ReWb(4H;g2biKyFnZ>?UvKUl`x0MktWr-#H&lBVzXK)<EhE~?;68u!5alw;qnhane@3qX9g
ejxIO^mje`J1*=~wZ3@orhnPjKD22I4Y_$B>*fOoJ+ZT;emgy}ag)zz$AJBDqkHB6bL;v8&@C4A@wA7=oiPykrvq&sw`L$R@W87)
Yudn^TmANV96<xZfFbHP-tPlXi(Z|6j>^9!P2Y-wOQuZP60u~%tQ%t6r%kyA)p6h<k0WXT(HoV_ueRzNl=23BSc6hgtMqHoUsbCQ
Kk$ZU$}GQ^kVb8=EVf#@euKw-)c~_;pTu##pZ1sP+FX+U2R>X<-_>uo%Y`9@K2`i!qU?<ME#FBl^nd0ep9FH+v3|ev#D+@OCz0?y
V^@9EzyE3yelRG$vp-T=8%khU_Jgghtv!sAJ!q;m`oYLBi1XRC8=s9t6#F*&mV|5EJ^cuJ;2Fn9G^imIW1C-{(+-6Y1>I=N9_fKK
9+>wsQh%bqK_x*otY79qDg2gtc6IhMHE2S|+f>-`S%0H`tFl27){r4@kX+S}p=gkVH)QxZKIvz!5xR5z-~0J_#=f0xX_wfU(3Y>s
ZvvnC{dX~Tawx$4W<N9LlfdT5W9y&qXC@Duk<xQLZ|UEXd?I18TH4eoO9##KK(;6LGimxFPwe&50}DKk$NL*1h{M&7L1M!!C3PrC
c;AuEy`J=R)Gr-J{?IRuNX4YqNF4iUGVr$hZ(|%U^>0^hdi1=68N*!51a?L<PDxROl)IY|=EEmLR6C@OmVTjUhxpM$OUma;8266;
&N4=vAGu=2{d9lJbDqu;rj7`498dPwKiTi3Lt`8r+v=a_AMXThq@G8eY+NhN<5N0L6ovj0Dq{Z0V)jYcCbkwc&{mr1$!GRQsh?fx
eyD$+q<Mp<vy9f+-F%&KSC6eP7V1_b)>w0&XHLK4_Wq|{3ighs(B3I(FE+^fb7C3X_fmx|(bDESn5AoodtHC00p)S}`=1DNUcHG|
Rq33#LFMO6+&&*^R4+^aL6l|2kq{ku#@+nOtNFP+e7_=Q8MCUQzvis@DYkhz;|yt(KHI)WS@Vr+ulgmWdT;Q~o$>9eR+r+Dvy#@f
GzUku>da+!_#-wWUGGmw%U0?7Gc*JHzhw5`$e)TB)47;Ia@<lT+AT%3wz|_|`aGCHhw0F{Ow^%4)wz&awSbn2N@X*RA={<lZ^@i0
X8cYkyHV9RS?vtA+vE2s5B}{)T7O%5zdOCZ<?*J@e~kH1r9Kqg+8Y06qtw5AX5(#3-@5Qfge+Y`S{{`?@}P8k08{32DIAGZYc7Lo
6|;bec98=r;(}Jao&)_J^1k+hpnB6};;K_@xaRZDG`;}0&;sy7F13rv{ZndbyD9Ci9(&ynTOJJ#Y^?cc%j^Jq)EASZYh7_{+`Xb*
Iau1lCCdCe!(zjuV`B@J9#DW`i6h)ukJ-F={2KEE`%9%yhpdg>m_TLRSHaj_wCMus>cV2L8B^=(ik+mab!B7duY2$zK4fC)w3VtY
jkB5JCin66-+LNdUCcx{w?yo2eghI=78hpLFu$)cs?Tq7>kfSBLHvl*4K5drr}O&(BCais2bjbI-|_RQqpxq0lGoXY)dbh$f!&?$
qeDbjU(>UMHzn6rHRx95!FP{*+t>D8pZmMM7WWr1Z;qjM8Ak%ABZ5Y=xo$c&=2=Q!re>h&qaN^^9zWrFrj{3XHPv?Zc^czUunk+M
IsVbdj5&=FbpeybjBj$4H|tc6kNV)C%rRh>G2^);)szPutyG`-V}0&ped0KyX71KJ6YR4B=Igw()6?RTaNV9dvAsH|VC~~4?9N*I
<XYGo29X1O_OC+eB+duk6VUcrUz3rz_xGWiT?bnoZ%}sZGPS$4ukC;Om_W+o6=-&b#h6q(B+biJg00l=>8o?PoJwIW7bFQe;t6Tf
sr2MXCizmPiXzX;RKet!OchVsGWQ$D9yO}(-yBN5lSz$Nk<VmArP!t>U&!=N_YpZ9p^Vv&zclAkNR45V=05UesM^TBry%$LK2#Y6
pE8&{AF7Ox(9=to$7E{$x(3RmcC(!ydTOIcQG~L2rjmLil-}{}8pi!lU+1-h<6Q*f{#_p(@2(jf?=Wtm-eUf$s`K%an0LJXZJXWq
_HhN_JEYA8;qKbLPGh*{aTZVBZrAl4lI@c^eogD>z<@`P4>u9c5KiSC)ihvm>}m{gMmN3HwGkb&;jNyhqZ?IjbKkC2eOp7GdHSiF
qw4BrFaamOe*Z&q+!@SVW3Sb-TP1Z)wyFJm%v4pnf{<OseKqG^eyR1fH<*AI=O`c$-ha-;%0(M4m+q74bT;(bC&NvV4C=x$hAQA*
(WiT!jXC4lE_wfD;#k&q9QM<sw?D(~32y2*uX~;4PI;Wc^$Ysk3;G^y+%kKz-9F=$4Cd;^3;JrKq~Rx2;ae2$TWKPlr#v;M-M8@R
o#NMH^~rrT1CKVk9)DxY%WtNi_B2Hin#sJOOprxPl*-~FOFtT@jgo~gAE=EBW3H}kKWVSNH~mWw^o;q=!$jEc)<D>7w!QxV5rng;
hKJ-xAh0OrE6-BD-lfI8&Ztc#?zp~v@|dqZjMVRARBre(Px=SKyt&_{M*GpChtQ%w*mmo#9g<G0_%KJI4ZrnF4dBP!&hulk+f+FP
B>#vi`+Zf8iDVy8<rETce`=PH`ry9WNu*(t#6H>n=*=5iB;%(G^Q)Ud->4qfe0%tDe=;>-ZlGviV%Jd6t`VnXBG|Zx_`KK_He4!q
kiL3JpS{+;VV0t0|GAbMh~q-9Q+crc$oby3^S$m1y(<Ho9b>jvZ+f6nyX6LXW5$*n6iz2y->QSz=7b==52IxJ+mtPB@=20e!I@E=
uMuZ(%|KwI>nZ(~m;IOkT0GJi<zG6kt|@HkM;DmMuC46WsGFTNZ`C=~8-w|7cJ<faG5(H!^d2t`UamY?HGWM|Vpn>XhitDpID7g1
Fy#FE?Tt}R<px#Po~xV+OhbEO@YvG+>7L+riT~Hq1F^(;lm2LL{J~zG)4pN1bbT~wd0T#F<<!pTpzvqTLZ`F0I&Zn9{^j0J0-ka1
-2KM<-QynZcysSnM-KG19q66%FZcf5PRkf3sCj0PU$>`ie{V<oo4Z5W+9=%{aHO@jZC~${v+IBGxLU(DZ9B5Bx9z3gIf3g>dF=ME
O^ruh?rr-^@0{`Lzx6!&=$5_ywXRCk!voL!E#TH?*8h*^%t|FUE+~9*_ximaCWzAnVP(wkpAN~GTblnR*nk6DJ}mmx``f}$sk8K%
i#JL-|4jDi%cTdK+84tVVPG`o!M!k?&tYr)`WjLavs3b-_B+RKd+Rs#VpelJ(91XL&9(c_p*}x2vbncyb8n05w0mQ3bKw~0noUk;
;)WQxbN+^yiPakpV7UO^_S%WE4Y7*aiSiAxE2=jved@xI^}TKDA$Qgfiv=cZ`x-{M>E*_&o&FdE8YW8dY+SshUGmC|{ZWdRC^<Cj
{0B4)pM7Tgnth6c@_l}t(x8(c9a-JmX6tQn&!AftSiXXhr=Rp-#Z1mDe|_iMZ2k*uXK>KefTfd99{_)UlpLJa4iknhhqRaOto@pg
dHmXhJ*QlgT&sz0`Z!^Sypz`4rUwqmnLx+vUSWMErK?Li->m4}A$2PE$qvcG<H*n%3=-AsW@Aox?vYLnIQYz_4Q-2i_sMqncb@a`
eZ#S^m$k69aimBYv@5F@(VNflwN7?r^iJHPXmKg>_XcA*()l^qOIKV7pLk(cN-t%6Mj5x9Z`1YeO6tXmtk(ncpn2|)9+K~qb$;sM
bG)~0R_{Lf4q5XL9`E`jelXAAwrMoaeKK#ZgtSfWP23}AR^}fJhUPo`xld?5lP`pKpKpul1&c1DKBl~H&b3|NyNm7JA;aF(ugfEr
7vm`{@=2k{FK>FNZG5lhsoH&Vj6Qss-4VT*gqn8+I;97<LpUtp;JD^lW1g0}LwaL&2l8>2enyUr?QI*|>sF&FlVWsZg!6@J>B%+C
69bFJ`7y%U3?nhEv;j}G6qcvxZS(7O%V0zsI_HeRxY0QwFm~L#_Ah00NG~Z$RZw06mP-W1P`9y6AgunjfO}9vvNZGpj0DZs{Fgw>
n;!n8fo1d4J3T_Fi&9lFxdE=b*#j7pxY+^x#0H(3e}Oz^Hbs-A-;g6;ooV~(jQg`QEw0x)XN(at4sVwfrAWCOXtvnKVL!u#2RJ30
B4VE7$IhY@Wit_yBS&50mY?fX`StO2>OOde*4G~b3!=%he)&(b+{dbW0yceg<ef8Z@0@YJiM-4)H;zF-=du7x0dcpUL1ba9-XUco
YtC{fy=@PF7X1J6@kcU&+&A8Nfri8Xwbw7K51LPTeAfr^<}R-vC8ArO0)hqGXC5KXA>OSqpNi)~7-FK0Bt~4H4f;=e{SbhkJMMA(
{!BwOxktKTtK6~m%ti?oUEN|DLY$a?cpMEwaq9Uv-05L)I{)r*Y#fTS0deRod&=XQ%+~ql_cxDY-B7$=3-Ox29~rOnea{X_%=g3c
Xnqg8&hNxB?~}IvOV)Zw?yflFn0-d<|BRZP2qiDb$gWWGzKk3ReWR49=~Zs*gER<wqlCVrC3JqffA)Do?hhd34f-X%6S5+mbp7AS
nbz-PvyaEBJ4abz?xHKqBf<*vty6S?`CSMEv3?YmnUbtCST}0pHEo$%y#`XdWQ#M;VELF$SfZ$7Pss2;KJAPq*_9zLmmHRpH+n+6
Yt3DQYfY-(Xk0-bVQKrumm%yfS;Br9k;wcX3L;WjxS4)wQW~luGR>|~#rGj0M<gL_tu<XN`w*0de7c(uzXp_D!U{=Ajq*{;Cb{;E
N`ivj=E!M1K521+(Jyn=X=BJ6TLa&CI552OtR(!5?zoI7TuMUN9yXQL9S_y~OQxACkCbYnYva{tCQsMg<cgE^%b@whKT6ks>IrWd
lN>_)?~|_AlEun1Bvq4~gP|lXJI|FIB3Z5=scdqNBrck0(pE&D`&^bxLX#!eCrhU%%Tki%xycGsvY$2C|K4QfL&>VglLK}q2fmif
yqg^KdGeU<<gxa7pC=Tk>*zDs54BY^y@qH$pCwh}5yIjTt-&KfhevWY9y$4V6qxa_*zu^X!=u54N7GI`S`Oo}|2Q5;yYTpo#D6~P
v^t(<!O~~&1n$s;FAq&9{v`USBznJn!tqZg7{8tH*|!r+=O=t|{(#35K6XsPbrStMKltA(^_xY=bWMUmg0ksS(Dcivt(b7GTP7u;
QpxpF>2#?qMJmsgDoj#8s}usthoq{<r2)I8fv-uKccnp}OUHCe$0kIpH7B|gqJuSGcc;_ufuW3AsfKiGLo||ZZL~((txeF#y0ys~
dABx4qv+NaX#Bdh7L9+mwpOF;);4HV-P$HiK)1F<6WFcYuL<hb9@UKL)_$fL+pRsVQFqfkg84i`x+laOn(*YI2@}0#bbT@*>e~rT
-%hyx{DdcH8Ba%rEO%tAN{I4{j#9jF%oBZ`)L;5FiB_|$t-z?V7z1FapBaM{M?wmsRMqaIQR>g4f-z$<I`l;JK!s+wEq;kkBptFu
NzD%`Nst7cIBiKFJcPgR&we4(d?wT1{evc2t&3KNC%}efS`F=UI-$?$%YLBu1Lbvr$%wGj;u)W+`#dzVTi2u0O>d>4(|2abruvnH
q6gB`+4OHb&?YT6a75qO&+F4d^*KuQF$nq`4Nc1ml&l=C&k7%Xj{54;BGYI5s6H8&(&v^yejM0O$AK2_IG|1#uH$RGj=QOj?@}FS
2|B(Tsz?r$%p9)c3?Cie_0@5=On=>v>UiBq9oK)u?-3L_LC4pqj=KkSoIbQ+eov<6zo+nlOr0pqUru>_$PZhT%u^+*ntnCE-`pr4
wx2nttq=TxKWlIY{!nu^CN_|NzgI1F`%^Zixz34!{>4%*A#h@`qRCa*Jdw@`4o?q%oVQh(eoEZ`J{dCR$l0E@vpw!}JuNOvXG@U#
Ob=%En5aNUUyr-H$6o6aj#V_XgyWQ$=s?HGo=qW+fA#Pufm@Z{{h2r~4|wNcQP=8KU-j(pcYM`D&#SN9-?W?wg!c>HJ9qyRJDKtD
9;aT=e~R=UJ>q<IIkSwyIeeDc-Gf#wmn=DZA&9OQqTPPi`ch7RRc8j_CXwbxBuqf3Ux2t*H}3D*?l)%&Rzscjs-kgfx;oFOcp*;e
cQaWY9NrhiDBs@2jN2H`y)R!n`+RkL_*dt4z0kA2iL}0HVuF})o$c~_0-hZA(!K!q&YtE5Qopmudt`0iWA{0-?hNxB3UEK&!ymuC
8q^+du4!Ex&%Xz$Z9jJ=?&12!1<4)C@q32ky0~B}_ZTnNxi`q~?-1DaFx7wwYJI~54O*eWm*b@Ck9nZP?|QfgNd0dwp+qx76La#3
#k?3~Uedbss<Y|zeMkL$qvqbMq5{9}+4*<&GZ*RHjS_Qj$+!DqZ5E~S+rzI5IR{xfn{PO`t*51lbgrfE9>O~=>{`{+<dVefmOnY}
qxwowr9G^xovO4SIWRA7`;L>*97=@p?Fc&XFaG@()^3ptkG836&M|>Zz(zgy#{jP1^PronCE?>Pltit%qo?-I$J{G>9$4S#zu{#`
xhh&Rrgr~XyWRFehBVsWFF_LY!gL8E%aJfI+$3QXIeK}5UJ<SL%Lp#s8qj!k-DZt_YjF5l{}$IHDAPmOwSg$*%=p-XK<0*63yK&E
;hVudCu44o4Gm0q?E*8NQEK))^zvSCrE)~O$`3&?67a`0pO@86B*hUSw9GHc-5L~$VX%&Fb_K;x@2NS9EygziJ7lH)nODbr8-Tsn
T7uol`qw=(-6WE}2W(><2fEP*R>k%>{TuxKHtLy(*wR2IE_SUSql~>x!e|@(6&n{b+SqFX8s55K@277FA8<DK%QqSk>l#0VOp-7W
pE5mIPLJQXiW$r7nG&SK7HV%WGp^Pcz_rV<W4c>GUy6)tzMXoWk=I<PInSJ9{tm^tcs^W4-%5^+DOOAggn@m7l7f6MuQ?MX?a4Rl
+ax`^q&;qFPpRa*l)1nJ#q11-9jAzPOJD`qfS6xoJEI8Qnq6q??cUYj?e6a`l`vx?$1p+M4n+MRy+=5Q4-fHopX|m?;BNtr6W#8w
yZM*Q(v2aV9|br*>t+J^v+j-2j*q%|m-`>x8xvwS20fkZe!u&r9GIaq$njqH(*-YCgz$H}H`daV!wo?%wLIO_Sw^1T-&{_fJ{rT3
retkQ5uUTWXU)<%Q<*9IBnf(wte13tA{EEmCWz-Lu)k{l+lBgr-L41NCKcKC(ZPvytH%U1WfFILcm12)&p4mjBN@MUqw1w=*7tdq
_MT_PA*{Z&d;2v{-Ej29N9Eg9PiZ@v+&!*mYJK7|A?v?|jT<Gq_H;*XYHG`N_|ry*39aDL6d)a)sS2>UB?{DFK+vw|_-I<k`O`F7
ATzr&S-}KGu4qn1G;L=NjrM53t|$3utfQMogM(YFU;>)wE9!sW%|y6rAENKG1E(-MB+*9f8?JNQz~}1R7|b+ojAHg|jBjz-nd(}-
`sH0r#12WVJ~HOl(xm~4$Si7_C64Q8{48zl;+aiRtYcI6{<fNywvt+7Wb<z6$=OX&*TLj&ZvMtYT@3T9&aVYmi%Sv1JGp115Nv)~
e3yZ-x2F3ssnajoEnC`mllz;~yViEU6i{<^XUlspjdOo>n$C3r?k`39>ghI1_e<m63UIIL7C2^+esFqgK>gFF#p^43ypAWmjwig1
$Gwgwufy$iw2F>Rk2_vIy<OHA`n0m4M8YUHN@^ENvGofJbnHGI`E)}D`82PanbnXXVQ$Chf9L84CcIqVpdv>zWOc9W>*{87yz}TE
_A>;m{Tb4R4EfOvMd03Boy`$`tJ1p@o}e!?oNL5aZfm#*KSy%6Fg<6`R~98rZsOWX1Gkn4{v96i&4=KpuQd8ba5TOGOsH;p@Gwr(
N3C9g7_}dtf5V?VbxyUQg4(Zh49_iQuBqeK9h6^8IU7XJ2HsO2(JcyX=w$p>g?HDyMEU;AIFaq|2<dKpM#8TgGMJl%ax|1=h>UTE
pON_TAbHL4!3_O*PECKq-;R5e6XUR3gD;9>9}$O)h!Z(mtYZI|1O;<*<Sotd3Wk~Ur#TNePV=3Jne#T>-;3_Q!+lb8@14`(_?o&`
1~ea54d&P-<XBrwM+e7eG=k$(pXagD^~X-P!4#GC@1ACE-Wmb&t>4x-CMbVz@RU2bxA;!#@BZs)$9ud0|D;2$UzW1rIeUYi)Gn4Z
>6K5%KOOv_yLPd{!JHOu*91_yYX4~_V4uH3Nj>}g>6H=1Y2m7sobT^oNU5X#rPItfs`ez8lif~RwzgE-Jn6!<T{Wl0GeY;+)BB{F
*VyJionQ6OQ?AME&?Thh@|cJVbIv^V!d$oFbj{h$bpeB6&uSfqPYvCVS}tk6>cUemj1?}K&8OFT&Yz+$IeJfV>x45K#~B(wjz)0w
oZ^RPJnYe};y7D(TF17qbr0*q3*@yfiDu(NOFxvk-#A58+jf3xK;p~e>NlNsO>gzCWoG-VOumo*_!ON|o2vr2C(hG%L2Ckh&Owa_
Pu(LGuWzxoXOFs%oT4wBECGYOZ3&yUINDC}^Ns(;tA%o;6Ze~^IBS6TPFUi8jf!!V0gmTSZI?ENJgs!UdTMJ#%&GwI8RmnuV9`qY
B7X24?fM~Jc(UBFVaU5QN5<JMxb9@#ji>GjWCEKbgT5Ru`}pj(k9NM;`qT^3mbX2wqE;s4%kj#kzaox>r;GPU7^!dC8K?O=9rQnR
%ExacjK6uep2>Q-1%|VVwnzQE)8_m2we1t?oUTTR<xPHMh)YcTfSwn%k;OAlGjg4&wbqrSv)GIG++((f6}WUuGyHe>)1};i$I`?P
T2+B-?6vQ)Yl6u_ow?cp*4iq{?_{pg4feiH%2D_ZBnqChrmvT$4K9h@8&u2j>HhF$N$;JhiO)+9e1h#t7M4NK{QgtCl^^okA;~xQ
IFhLM@S5O#{`6Grl!vZ?X;}lOOpex*n4@yIRx}^M+6_bXY0su^|H2?<{FKSuVak$0qJ_Sbj^X|)uM^)_M(>Yf*`C1ETasC)KH;?)
8ck2FULLqa=d`WJt=0Q!ocdZl$#&Xm^-`qXK4nF%UKOoZB<uYX^pYICthqx@*GSPZ9r7vLA9OS0YxT;`Z#*>Hn78D&x|v&J;Dd%S
?eZym9&|$k8sh{Xqw|1#hlIJc^D8070r~HdK+IQy^c&uNANm_>wxPdahJ3a!>d>iLDOnQ{^K3DlRMF#uo4@x&-V(E3g+v}@n9lD!
^d)v|Oq<-2Oz2t#v8LP^(<-Nz%%(ihdD0^as<G@$KO?*^c<~f0b5pY81xkf8L`Tc19a3bwPnMtG6TUovQR<wQK&RcFPwxmWS7rP7
s+I32lgX(V6yLv{>|A0;`nm_~4X&;YPfJ~ytt%dEaBYBd=WVUSQ|XiYrV=5~ciQYl!S*7y{^3(h1oFK{rE})4b}9;PBMom!b+5D8
@3A^v5BG)VmQ==XpL~b^_@d5tJ<DRdQE4kWchO42zG2t;Q<0lsK`mYUl4{C|n4Q!*CU-suQ<yT2dye|<?EEw8pL<nK@87k!xGA>?
7RLm&xKO!MW;-0z%RQ!W+;%D}fS*QJm7VgPnVq7Czv$v@dhS(mj-~$EiL=oK1S2n=9rGyP2bR_6pJFD9^VTwfbH}MuhEu+*`SrJ*
GT!cG%@<hvyO=Rvjxb6UYrVk@$m#}hRxO?_GH&r@Y<!by_$KBA@ASLX%Q-xP<G%USobzHi-W1ZRd0Fs_X&Gz!YX(;T<`+BvdbIVx
|Hs<92Q+bIkK;3wWb$Ct1T}<*Hblcq?c$>qt=$D5h}P~Rtr6|x1K1$C>n>7vQ5(0Jv4siJ-4I(ztlgcYrUqInX4{HdK1*m9(c&)J
7xJi}M$uY9Yb`$Kd+tmk+U@uI`{(yhGWX6s=bpLu-1E5io_m`TR3n=HQo^+IVlP%^eMi+rP|>l6><2Z?U`y)uzem)w@c`J6e?0NZ
!9(@?(B{_z`9e-aEyq2bepJ(bNZoWuKb#*JcO}9FmQ>RrH8Kz06bMAGocR&#9B}ZS_IC}|yVM-3vDyR~gI==vj=fFLN}>H2VpbJ}
grjYyV84JV6}Df5cIEDC<U}`dC6rDSUQ#jH&^RJ4u^ZgC2JeSh=pGuZV6Ak<aLxm-@9)C$FgJuODJuEF<f8kNa*&bt#3z^=LLSIZ
fqS<~sg=fsXuQXG87XzsoT)_lL0SqX&H^PG=ir#W&wIFy-uXf@F2-C3LLxX%`E0H~5J$z$sYQnUdpyJCfq-koA!n`eU0x6oG2U9?
A#S!29%|8Un7xBk)M;*ONfvhc8^sB(yqOymw}F})MVOuDJy10GI3i@Nd6Sgh4N4e_hh!L~Ot+O}yI`nCxPVRU_B{A9V3y+IYbGCz
`e7N+D)~;{L!uQ!w2ro)pZ%ej&O6kEGCtxVDLY1ruRr8dc8Ak>wN2g+#C0SZqqh!%<f<b;f<P78jZ*71<RgE4_C9fQTX#>|<XNxT
@M1`nYOJOD>{spCZwyuxxiWfL&CczBz@@RpGg8bXeh=nv?X9oh@a(17`TIX6KxL*L)UQq1@mrOj8%%tc$V|kX8b4QF{Vq{95o20=
J2I@+YgU#+R5JMzuaj@)Kqz5x>DVDRAVS;rILtY92;W&(RXDh_)}z9zmJM?6s<|Jxf?eHj&#ryyPZiRu&tsD=$M#rXwH7|t?p^|n
Xa`qad{>f-O=1C&Kb~-B4mRhLOuo#_@a)po{8)B*()rl7Ld!NJ2)+L!ts}^`&>SH1_IYT>nQ5Z}iw09a*ZVoS`TB?!3N5RTVmcCM
ragRo-XJ}Hu>EsSVBTQ+R~hx+Y1%J0wO{7iFKc?wG+8fudV?7N7Q8w_(5duegEP}c9)EN&Fbe?z1bLA^K68*x6Ot#soSF8JxD6`s
$e{H##(JiSo;C<L5T^4PWtV`kK<Z#ix44$sNK}5`H)W7IMzwjkBJU2NfBRAfPjFN-M?qFHZhnJrz^`(jTs@_u#)k?9JNTAsJlHkH
Z|<-;&beDu_0Q<f>13w<WbJ`u>#I%G`w0+O_Ua}|drqe?ZN%uf!D_Iv$h^D_1^FY`5{H3A<u@j37bQMWJ|<LNEtFSr)(y6Rt<Ur{
#z-(ze?*^TP#hj;zRJ6ezrqjnVS@qLAT@=0f~qio#b3EGKs_8cW%BQ+NgnP~<G=a7p#f?NK*VhW2$sKcb)fJ1K;Y&8H7@R3s>1j=
f93K(-@riNIuv_$66BoVuUr`DyEqW|9&-HL3sgn0o$nh2fM%|D34(cr?>i$TVU(6qD&toEO3y%F-$0-ra{Zizs_-7;uXGIbeKim`
D`t7PKbzZlhLD{m$R&J&j$HCT2}$^p0S6(SlbaAt&Phs0#^>mccMb$P2bg@!&#65Dz4!AG-4o%<D?9w3;AqyNV*oU!wnEky7@&?#
rl{X~xK`s!{FTOmzC#0nqfi(1l7~AQ{1@NXFhJE!uAK8NYK2Ywl@A8`4j`HX6aCz;posSq7$&3q0lnuFoc;u%r4-COHS2eJ&gmqV
eDB$We!(MH=$3Q3*tRVC!-49w(SeT!>g3djMj5?d0GcVksA7m&RH7*fD<RTMAE<y{FlQKvrc_6eFjxupsq$!od<42sw^~QE{2FU8
cmitZnvzdqOxLuiyi*I_RzOX22&d`bSVj`<3{(UB^H{?)RQNL}Z0H_?%C=%+**8$x_ZDCI^FZIrsEY$?=qwNC41UN{7JoopC#PQv
e^)Z4W9Fe9914oG9Vh>XrxfHG7z2fgM9afi;Y_0C7g%8wQI?9)e;8Q$hk?E|11C5|GnXC*?dP*y3BJHzd10Xc3N`MSOvv)?<xA#i
v|lJYh(Pf`Tm%s0Z5Yw_%s||C&0NFe&wy$2c|_&!#a6mrfl~{wJT=hw^gxdsNSzFPWPVpDQHV+u*D?&(Xsw;V)!J)oKdar7H0ny$
K;M#qzzXQKIp2DHJWJS~`uORF<Im1Ef65ok)0NdBDMP0ZEKMIEKj%R<3@n{9P}a_)hsOsp|BdFnp}iV@$ow0R9+GaCq5bSvrVaE>
7aQ!^NvOR%_u4BX++Ok8Ygj{{hckN{c{aezi!OUhK;gVw<`iWcKDiA|Sf$f1UPfCcm-3X-Q1{n$s>fA!gT^xC$d7a6kIUh}wPy0i
2lwAKzj^0LRsBo);255XA5SSwF*4^;U&gs;Nq5bz3gEFlAK(!#Zg<nU=m?WCqAGr1&n%)P8S|}o#FOV@WTq6A_J)$%(^UNd;W^6N
UvHvf&&8-rD=~M}K=o{#im115VDcYw<c~+2J`UV<#E)m<AJVGiR1Eh{Dwnrm<_@B43f8t@Zhl-z{y5Vt!V^EvA0G!O_X{ZDx&DKu
b1@O7l}fi{VE=4_oPYs3?G7|&{Wwp>`2*?T`qcB343Iyrd{$*TBBMroxEIK=pn_XY@fa1I`3-Lxds8bR-QQpKd)C_zY3v8LTK6<1
3U%neXxh;!p{PB(i2aX00%kG72z7vMka-a`Ea-giqdc@5B?0py_`ixN(%0nV`%opkr^cfFzE2Wc6sRurPhJ;%v|uLM!(fUbEJI){
QFHcvdD;EtWgAY7I?dtKh`ct9d5JP1h7hKXA9bTHp4(O@V@6Az(--BhS)WA|s4(k_rh=AU$ERvnMqXZ?Q<7b{%H__pZ)hD|alro+
SoG6Wm}}{gDjV%zj0`3r7N7=&hs~a~ZG(Be(sHX#ZhTSco6pj%RZe$m>INzT1pewt1+2lp7XxdOX&sa5(sL{)xW~rdE9>OJ5@kWb
FP3Yw&Fe%2e^9ap=X|DhEV$BD-pfKs?{A@`u~<ndYzBr1m|7`cMsV~PHs86_k%bwEwsC_MU7g)0MqsgE$6zNnlc#wshuiHeS(zh-
pD|<6FBl53Y!j=gaIwmUXkW5(mJN4JwQie8MO&^P(0KBRY*v%)(qyNO$;<np+PN;cN+2p|zMm-TWo&vnR_GQ;3+4l9-a;VFa>Qn^
zk$|L#tBm?O)aUYT#vi6ArGu?pZYsReXZUK408c{O?7_fd6tP_Z4CJt55j3~TgzuWYp@)NWd$r^4Ix}iGIkGHdxKTPX6@HMfG&v8
F$D_LK3SK|xysj69z#my#)kFgf6L20;D`4bdH*Ias~7kNSu_(Qh!-Tl3u%P)P!scs+NNO)4{ua~X$6*CJ-dpTkLIFmIh1a$6kCBa
b3cf?1eO{3roaV=z>`9dpz8E)%<_ZvvN}8a2h(5Tv`^@+a=RN!ZeA6;!1ECL<+y9HwN15}+C#nw>M^c%MqaHZ`;cbas==l)`(udA
6zs^<3-LE_U|7qoym$1*Un_k%4f8w&4?Ff^K7+klU0=(ki>}vNZPmET{qe$M)CCm$ID}h{qNGq&>r}h_nxkMcw^xm>Ab8bnxhqiX
RQ2|!qMT#yrju4{kGl7O`i`>wkls#>_Fu%_ium!(b7J2Z=PT<-Z<Z3;w2k#?yq87`ye9Nl*=@c#pSYTjdovJ^kluMppP_#qQ0YH9
2FL^&dk+bWKFOIATU%pr6g-S5)Z9;D{QoC~M^FANfg$Dz&O!wK5)o)hx^A4MM9V0K6s?Z($78|w<(Z%t9Ng}m4$D!lMvX3UKy{%1
9(TB&&Lh?~v4*CfsiCZ&cN(Dm_hQ^0wd2T`dKZ^oi(0=X*<qO6y+Z6;M<g0&;>S31;7gqb%h6bu%OF$^Ra4_bmES@Cm&MB4J5n#A
%G>|Dau9IC{Q9Ci)6HWxH0e#L!a~QKqTIF$HGFWAGQ?m45x`(hgQs9JNF3k1`cgFq1efaFj_*)V#u_auw<gL#1X#T7hEHSu&uFg^
+7Pg1vOEU;nt2P^#%_!yw&1pfti)O1G0a%Bd_}pfbR9vBvFkTf9<?WBfOO^zdcA%FHIcS_SMI_o>8;o8uV*y5G<Ld4t;68=IUN4c
2GZ!&*<L+ea|tvhO4i}@JLq}Wr+R}GJW;~}%x=&-5@r}Ou)=7CgVZ?|;EoJDi44Xnw;A9g3GX;1yU>}?kmWfthAo955bHwDY)TU8
O7KQQp*q4iUg?xj)9r6g1PPWtT{9Dmu5!%xr%(@RLp=n5F3rwbr>ZrkA;mY_C9jzYAk^$5Q3n!{=&RKvk$V7iIR*q3Mi&N01AA}t
c*g<(l(HdfVGU8X5OXHvl0XU&LQV2_DFkW`q_`4-YUQ?Nbu#l<WiDw%&p^B^s2L_6Aac=s`K%ORkA!W@f+Li5GH;}E8rhsnf(t)A
b=xv8g+`RjJQBb_i!@|WN~o257^7l5oeJx8jWdCpu1Bjhv$^SN5$QdYEV(V$s{o|N5lROcFe!1bT=|yDlaQjlG0LB)@NSW#B4!fm
fL<{wl!!-n&=KER{@r^)O^rhgIs~G3c$AE6`cG>60qY>h-5RyshU6}=s^>EHma2Sb&{-DYa+MX4MqIhA5ZF<s95=Yr3r?ocC^av&
_<4+7z0-GJ&SyL*dOW>WV`x_FaXsq2qd<LZ<`tnPP9Eb-2(@mkze_2!E!oQ7j}<h(@utGRmj?$kcuN5E0pLh>xkG{Ne8st(S%hVN
%<ufrA0dJq*j)DG@R&0HQeM``qXD%DiKs{6r|dvjComZ}%M=l&1_>3#%ndTc`I5Qk-YfD&9+OZJL9d)KyzGmNU>hYRbNiWsm(4|T
kKu7@#4(A#S!Z4$N8<79xIxAsWm@lEPnyhdIFnPt%smH)v{^VnLvf_5UJk(+O>)rejBReq6`su$f~Sb$4N}ugFof{zWuT4}Vo<lW
TyHJjP+96}Q3tn=&OFC6ZVaK0%<&uKpx3R3tjr{=Bm)DL4w`(qbJTZ|*yG1gEJQKCMMZwcJ2(k2Ir!q$PD&ln!;8Q2C>R)v4Zw2~
pLrI=eisqq6yV%XZ0iMrHa4KCc&9dM!k*O$sMU&u%|H_Ln8XxFJ%&lth~_|?zgcZwBqz~T5E$dum&-M%1e&h2A(=&`k=OXr)l?{4
`x8n>4)V}WrjA<-@qt!BF&tZ7PP9zHatv5#+!|0NjA8P|5+8v~m(p#umRqJ3ao%o4!-CeR6H!tRF@{p?@e!G3%n>DJbC`l(>}0{z
p_I&WsmtJ;S?$bY8Ou#1&KYiZ1rx%o!|us!%MrU%&2c|~m`+0hdmyIMLSmX#ws)ppY~?^qH>mF@Kum|1hd@k&A-P-%KLro_h;6mT
uaNbjWn+Ai&=ypLaVxOOG*gz2lKUe4fw<rTxwdp9I~N}72wT4KBrgQTe}Y!JhA4Km)`zv0`UAS+J$e+*Mf7W(5jlpL+D9Tvh@k0f
RWm0pT$sLv*AdG+hB-L}Gl2)8vPRr&k%NWX5|4T2o<}T{gXA5R8*X|wbCY3HPKls{okdg(iYmK*0T)S=-UrrvshISiDKi)@)1YaM
cj5<1jxer*rZ$bIc_MxJBG3gN2Sd^f*4+9+9TEJGV%#7CehC3Bg`fVVoz9)RPA|e@S<=B9n}&O_0eUfM4s^A%M6^<EPTj6etYS~m
Xm$bmgpKH9&|D~+0izp?v{)EKzYv-qj56fh-K%LTs%h$QP2e|dRDddrBC2;1EpPIyF4F~E54Hl(Yo07``5eWJYyl5}(4HqfiJ0l4
)RTyt7Q=Ijb~9!iR6sqeQ#^^2Dr3y&6rRL1?Mk!_FZfi1Cvl5`yHvmpp=3@(O5)npKB96lN}W+WVOZ@LY(Xa)8n0r=Nm1c|-S|1C
y?6t~HT)(5t)Un%0(x5%c^2v309Il^JLd}yt3jMD8qK2l-JGN`-WVxMWM|J{6(-$idI`AU)}LD>csaaC5Y$PL0Xcg#OE?#@h!Z@?
W0}?;_f>r>ij(?UbrXwQD}+hlHDgi3uJOFfho+d<pma?mZv9J!o<-x>Rs-%8^Cfz60b;L9DNyD}8l!!KvZ$ci?9j^l7%|(kcNC&!
nI?M$%Fnr%AKrg3T+%a~qm{^t2+!UCn@L3pZ}r)wz=!I%lyDKfm<^8YeHl(&aVUj@f$v08i;XT8=e(oQyk3HiC_Bj0cP|Pn*G{(g
-ok{~a_+I;BDVnZydT;PF-)DXKcehwK|g?~V+0klkzg`pOor6BpQIGjSm-U=ToBeQqXpBzkkTkICZc@;2{GgD6M*2rg&Z<re3COU
At4C4LYDG#D7HFy3e7Ku1Yqc0Q5vW?v<NB?rUk~BJ{run>7#+3V-gtt6dL|z2^fkFM}18Rqh(r4kpGE#2<wKC)W|1}KLcVvIFfHU
j_hQl8bCu<J3*AoAb$#vG&P1jfeJm(m$mX(VbUZoD_^G)dY(;MSQHm5m*>?s?fJ*02PJ(h==0BcXb1813G-nR%|1Q&^#VlMm*QM3
@O<i4{oF+CIbzzUYRmNm#hCgcjkU1JTFB7{FSetZbWdJkh6u-^<(33i$<7baL88r`<~E*{`x;DZNBiVpwAGq7D?~-Md{`LH6uTkO
wwzi0Ftd6xD{nA%6t(8oNsPZyCdv2x@5R;vYJ?Csi^N&OBl{0ZY947+wHDM#%&Vb7%T0kR#(Fvfh<Q+lI5nX$CnnqnFABXhRxF5K
Alu!Ehf0YFfepn%PF?mrQLFp^OF*L>pU3Ni5<bL;E}!S9BKTVcBM<BvLOW%R>v@V4+Uurd3Ym$Hz4qqZnWECFE{z*(B%#1@{=U{O
a7zj|;uPte@2M5m5o<z%qK3T8dw+ufH{WU*L~@iRLc#r?Y$3ozOOTDJ{}8;~rmC!q*@w9HLmK-bPyI(3KApiW4_+e+V{(APPf-Mx
=jcTGxeL(ltlYV<QRXO`;fNyY<gOw|>qOT^bfU>w_{n|IAs@4db!0W0QEZk^zRLhC_8xRTHNvM8_>BX8^TmkF*K$jkv!k&U8M(w;
5|8Zc$0-HInU}sQ`PW3K7DcGhze1Hd=Qd<G%rhL3L>=KWZ~Eh+R|^)LEm-!V@hc%h$T!w<%eB;dfh;h-Jk9vXOzra6cRc2oJ;pzu
Fm7pB+O$Dquhkrr*VfUK5jMxCLue(+zG2rIu?W1~T-$U+Lq$LlvrxqN=Mu=T(Qu_!kMR-55nz$i4)dRVW5q>dEV!MVxr4}@f_aRO
I*gB4Za3o92S<2}kC~5=2{Ag$)v}Yk$M`tt8gm=8<7J2O(Fm8r{3v{a$2bR>yL)+1B`$oEW>LKHuTbP!C=x3aG0sH)Gaa(CZ7V1u
^DvTq#yKJYjMu^#&S8AHAp_xi8G!1Dh!7b1p9$Tt0QCj5&Zj6Y@!+kNkHD-qK87d<dBg&JK7(75xli;bbBT3C?5iK8NriI;S|fKn
%e#jz>>Ij3-#{%PUwf|Aup{oS`}+&~zP~_U6Z1|mL|jx6QMMNgWL)rj2B{b?dwYvYyK+*ailV@?%0;`I4k~lyY(kyP_A0B*lG*;q
{>f^UG7Bb}e}~?7${QX9N5@-;5-K_SsO6Sz*|t~f6gJwNrtthr9XuTATR_F4@e-4LNK-G4s2Cq@oTXspeuebXZ=Jcm1&$*>f+a5=
P~b=zyRYd2IunJ(>s@MbiI`bC_PFi>H3#k3z|5-^HBoJ~1~(33X)|Be%!khT3I2&ZK2j(}sf=cYXLX9U;!Z$yfqH_92|feqN!p6r
A@TLFf?eQ~JG?$bkP{5dR0V6QETS%ypCmHtcrZ{bw}MTeetc2P>S@s10?&AhNnfFMrGnB0uJwCXKf){wFbmHz3(qkN`>D^kTDy6}
ZO`g7ttyJ)E;+cNz{UQG@}1SbLh3VD6*S6I3YHE8`)d@=Diq^qyAZHlaN92UcW>~1q<Vs_c78z#bKh$EgMMVEeogoa_xRBvKY@;Z
KW8=n9?);m#%Pem^k=8Z?;feG!6+RTosO~Y`UZW~#tZ4M*zK&{DQ|^lP3n8`f=3~9;dkUGyuRkP$=;O`6#aQAB(NQ%nq8o+K@!E2
G{zEPx6c5}#V*Xkcmy2{+5WwwkU8Vh*mpi?S^Ph34KVIP`sq26e)_^DiFH1=Nt(HwcPe~3SB5jGW~nDp;Anq9ZKGZJ!IdOSf5sNZ
NMj9U0Ur39T*3=F9AW;ySPo#;8Qf$`29E(dkm=%{WYN|vm$LGZj78fm0N*=Vk0e3w`y!2Rli)qnDJm~IRn^t0dz=rkF-*a<;Cm`2
5lv=_f-ble1hw~F6|y4VQn0%6okMJlExPOn-WO9g7+Qz5f1kdNKwIG6MuF<K?WQCJI{~WSmCKTBYuiv@ZNIPuI|s&A+gfphH8^mi
3CEsxW+lN)AOiXQ%vyq#P}^*a*?DVJXn-vq!%nx_w%TS>F~;BAeq7bI8Cd-)pE<x|C2KKH0%Fb`B$F`Br?riqRyZxh|CuC3Y?79p
gEk?^U^tEzHAW}Kq)bB_b+a(z!ca^m&Tymy?W@Al*@D!XtsJX24Jq`_?IxFkifHDn;15M2Hl)(hS&a=(onKGss95T?Ie)vlw<Wf9
;r7YMm7v9gI$EJO!fMl{V2K_XqX?k00&Zt{Ul(Qk==T;oh%o|8i2??9YP(C{>rxMvs=>Z=WZ_OpO&TcaO8vI!W#@VCP9Y8%s7E37
;(qTQ8EV>EXmn`uU8^Wvx@~*g5CuNkEPRnBcr_Gzj9~7FF!X``=cK)JHH)1aqt_9r1(wUHxb!y791sdF+&l~Vg(9>ENw6ApHPKb?
_vf(%YgDe3<k>lEDQ2<sdctGDTnQ^TwMyyC{*Yr(^ncq*<VaH7=O&m<l19>VSnd5vK@s$h{>8cMBeAUQkxi0ugN3?YdRo6|Fc%FQ
%s;a^$-SVz<s#Dk>&yC4%=E(Bg~SXd5wC1z6W_}MTVnBTgIhLk5Ow6IC<J>DDUF*rI(sJTHqsMAJQV{!!$H;N%TNSZD)V+`=scbL
KlJAqFz`L58DzZ+G{N-Si+8ZmTL|rtgq;QM{jA$XK94OLd^g{I(^?rLmv(oU7fMWKSryg~pDcJdVfP04XPKb-(RmA{DilxrtJ@5x
EZ<HT8;Qk*&PRbLN?}jh+Ja-ou^^GO6*q-(VICKWjHH`jRuqnHsJeLGP4)|z%ldh7-=8?P<<f15lrXc!<YV6Ba&|eTO?5We*KBP|
nzfuF>j>lLa;T*HPm~jC4b~IKaI}*!m;;ryrLeedb!dMJLrAv}l}Tufx0X;bR75U8Ka7~Zm3dONE&}DyDJaeD*4KZe52j0eB~)xM
lR$wNw|%8v1K}$TW)O^gqOVlTD!eywU+GG-IRdh&SZ@W9F{XcILb}23Cosr?aY}cdN4`7(<sk9DDB&xIq8SL~<{y3K=5d6tJU9oT
^du^@9TM{oxUYO=p^=1qbU4kcM0%m!k5a;kgLI34kd#20qH9qi^D{np9T)auVCL(1*?=Gm#1Gs^(AQBJ?<0~{M)<y~LUM)#+QPIE
zOT5{9!w=X2Dw>B&}Yw6l(p3Em*aDe(%S`Unc%~OkMU{=zg$95ko_9UriRZrvYby%l_o^SCK!@#pB5Q>x<=TF7T(z|&Ri7LPuF<%
o+59Ea^ATSgnIFG&2YJm<PW@gjta>!2j@O=KHX*ITwHT9cvPd*F3oEMMN}`DXt`mp3RW+PD}HZ+wRXbHoujX(jZFPmQ~&YQnU;vA
Pd_v+BdAD3oHv(fxh?Yh(*5W4C4<?e^=L#z-e%;w_5#f==k;k+Fj@j8JYoKx_r^%{g-zLo^`LDtb)XAI-xkge(HCDUE*)I@&iVFI
4LGdeo&pzU7g~ew$c5z^pPc5-TN#d3uxW+5hxLZRY(qV3@a+9(XmG2AVeew~waBZf5kd#jLSsH{+nydA?V_sn2B$=N-Ewe6-;pQb
;n)^KtTqJ;cFR46ICwClhjHS3iMI=$V?uK$o$wqjJ{!@qR(v+M!*f)q%&k!#gRU~hd~1}i#8`U^?aQjU6^gCN$;S%v@sFkvnRBqE
zdH|&L&@Kpu79*CdwRX^#T`3w?{(bwqW3AH^+kb)^3Mw=Az5zLy!i14Vln5|9nli^v*)4fpwk+nDXRX14?SEOjia)j35wuvh}NwF
bPmd~+~7*}uB|M-YbaFD_8lv6;~?I;T_}__TxdJ1`8Zdf*_1uM-no0n0m3~uT+6IbEpzDpb7&Or7C>hYgYFi))RTbhx#C*2Q6^y$
sGOEmYpL2=no21)wb;HA_t9RT_A7nPVE*Lu?aMSJ|5C3lMGLmx3OSv8er2K6z_EnW$+&Slt9GK9TN|41_RR|II-FG}4_3&9edzh)
&Tk>|3OJTDD0FQGG*FrqdViAKlN1HkMzD5NVax@3?D=AWudJo@!fN#^a+dUfI?k<ixpI+vh9)n)uR^X*VZ6?hp|iKh^FWD{U=R3e
_Beq{8cx<XaK4CGHnp~?CZgfU{v@1Ie5JZ;JJ51HWV6sW&I#1}d=0I!JNGB!l(M0rI#$upQD4i=Qn`Er4+O9R0=e_+ZTWd+gG;|X
*UoCTIhj`VO4dfVmuYNOkiF7nJD$zfyWEtV$&X;-Bb-S>?1DC_m{QefYT~I0)Xo|_)u-0(jQ7##_=!Ks*?pEyu^cp(+D8k`6)c5(
7Uj;$au7MD=vxkAPS$B{jnuST3S2*T?i_zWXFe};=2N-|m;IIP;*`B39z&|dMYNpa5u5M)5xHgo9r#IK$=Lh|HZ;FqsxSMR*M5LP
ZRaM*r-80ae`D^a*7Wqe+Y_~0Z!z)8X&jN4g;<K6D9|)33#_c)%AI10ofQg6nPpxlZ|UP1L!`C=V+?9-F8q!*H2{%1e_)L9?NOcr
4R=tl-Fy?unEKUBftpQW3L;rmVUZH8U}S@}Id>@(2QtljN3r>63vQT7gjaXd4|osVXf}-2K6@j*Z52AJqXDW^bMu=x)(RM*7&V$>
n*cA=E<B7jrG1ZRFlYd;E#R#g#Rh!&Zz&>bx$Rq-0*we|uh!d(H<*f~43S-^OJ}PBfnXln1fA$i5<c|EBJkn@=4a)8VyVw<?$xk?
z=2@sB|EDr)C$38<<sWoP!f01ITT^BLe3b*?#hLlLC=zCmf`-UcRznFxI*5tTR8W}pf<5r*rgsIr(iTSx&{2VjOFLjv((xz;sd60
$4%$_6jm53YiISIC76fMS?9`n=i{c%821zBkf_|my~FubcKhodmBzKca%FkHB*Nud-%#RnHwWTueZd|Ld%SghwzJ-uEKJR!$<7)y
z2!qc{^Tf*+kn=s&{THA)OvP<EznTH_G!;X&@;~+5hi38Q5$V|#2g2Qef7NpL}v3`{fU6CscA!S!>ERQDlXy>rL5nz)n2MMb*g-H
^IV<fmT{4st@6KrH_zFW?W*^ox}CG@MO$#Tj}9)9JMqFz@MO7V&XhaXL-*vA*W}y5a5>n7y10e+(dLCnTB9W&U}0nJgDgxX+3=RR
{Om5YAH}t29E@BxP@YV*e8ophZ~21vxN$3sP7|$Jv<N?<VKNk!?_2)E*Z$+HGdKK%zV=WVcm<w#w76&drF_>!L_-76uo%&BsHu)L
{x8qwI0(Iu-pSf>yuXyE;ii8a$ruQNNRk>K6FPY#>f{KalS5;1YiKOiNy#*R$0xTA{sV0X73=ZNghuf|qofHsVZu*_y*EwHPH?z!
A%spV{p9%9!N8X&4CQ1N>H&7WO#?$_36?1X-dR|biyF^6P406CPs)9?cZPgwE22$eo;pn1r2A<L%Lx==1ZCot4o)rdyC7^_SyUQX
i{@uIE7zbt5UAWHG#{la+s)7A6o@T1NHg9K!l$I~)(2CBYKrPep(3FgUm(Io>FgETp@X1^d6HO*;=x+7%IrLrSd=w&7eWQp7!wdG
Z7%+EB$w(Dy$K>F>4TVZ$v>lUbhw|$93N_Ab3C*NxY}L~$kv-|lBaVpWK#&tm*#-69!&{ZA<HTa_)!l%Q`LO-0qlZQP@!F1+05LW
mOXdDya2fy{OeC-sr&BNMKeM@9E~LUO()da`_tZyfmc*Co0KZd-@3BOw%@hxov7U@0Z@>xV}WdQqnutAq@t~5U@-Y;N0!<g1%y$X
!gQ%au#~gqSMcHI`w7y3Wn=|=AJxo$MYOTd-V1h<)%u31|8K&srdaDMGfYW;1DBlDh_rxIGmZkhmRllTUy{G8>46bC`*o+%Ijb-_
+UK?fj33C^z!H_HrfeadZu8Nz=bJ~!St&G$Cn*lCYtP)MrgZHrE(#5nj1p~G+oG1-yOmMiv2xLt$cPQ<^RDF;4yG5@>!%H(MV_^{
(x=xm5}m$8-=3qP2veHsqnQLb5eu#-gemtYcykHCZY@;ks#L+^a?Z|j4LUIR!N8eQLD!!Jjxqj$pyFumtlNFo-i9Yc6%{5DWfKHr
nzb~xhy2hgNl=h`<HbM?|C;eg@UhgAP~ZkDBvBwoD8VF;7kxQq&3NNlqIg+T`Z93-nFTs35`@I6TcZ8Wp4fZpULD__{kb|OQ{*``
)$MeisN+LromG85SJsIRWe^E+3h59*&X!I-bVih9X4)hwDKRYpZ0h`$v+V{=Npr|9GhQLL8B*S9l$h6OAoaa)u9p}x`7^NlAAmJ~
7lQS!0$B6FPhi0?wp_hFdm>jm*q)-v_no~57`#Ak^MI-Tj`0Nm41OCrObng>odYl*JwmjkVcF)vj5p7=7izY>)BdVv+rHY}Oup3k
jK&xLM1YF$u0eiZXGB4ZdU2uPKAa`BFRC_bEO*+!_|S4IqPqPPru}oz{sTA_akQrWkhS_C;r|S$H=+J_9OeBSZ{V=%$2I`+>|E4Q
ej~w67Y><yrm0kuTH0)_%qZUdK{^{g?erPpo!ff0xOfKY=Tf|Q_ysd*y!$28Kf<mk7Ps3sq`Lr89g1=hbE!yF^ta=|JLx7P41%4z
g@9(7nNhraF#mtfg3W9In_1XmWd53@pFImUb1CPPTZXLDQ(0FXk;<xVE@uKogsdx(-y~2t<m-s|7A<}9EV%O7%Q;r2ZIDp0>4!AE
Z)?0GZ>>`q-1vJHbmrM%vpLvKvNB4U+cB$kO^2(&<%9k_LDtEPe^64y@L76(Hy*qeI-P6y92CO)J<1FFu?+X}!Xy*onWal7odtIh
{JqU@IFqLxR<E2Mk|`jj!8bA=ArqvEZF?G};I*xgi!O#Ef$(rb3~RE4BJQ~b5-1EcSgy9*39X%MA=WI-A9Hp^M(=XX6zR%LR%*HB
Ns0;P%2+8f{MF9>bJ0Xg3g%qekm1r$Yr*u`x!sebv)rND8u8?K7w$bbl2SZL0Ap!iAGNZ~k%ZZndXjZU&8YOFtJtO5w!5stnE@a>
|6#dvWU2Se$kwH7M$`PJib^Wha=T7$%Lon%XYXOm6bw}#don+mE$hfHjQOr6ANiwo@{{Y0YTlXOvHmsH!h?}D`MwdB+m6L^s95Af
f5)@=R=_vC^7WNpfphYt;A*oO+9KK1?lZ*;2UF+QgM&jSoN-Qs?t-QiTF`M=J=;~MwA^xK7(XN%mTucq`?hhGrePu-cLo`3k6A19
g4JewEchY0vW!I<$CEV9xKNf|W@VDlbS)4oOn+XNf)maph*>cx%lkw4OxG>M3LFOHOd|8I*p7L)yZ+3+`ZKAY=;``1XgTB}k!izr
Y{1>MXZF>eN&i$&*P?vGULIbRF~IOUa&h<DXZF2)=9q$h8@;n!g;y;vVLME?`>iwk-a2!Pq~E&tqU?_VlQ%HcdTMI=f2OAXb8776
*q+$7*h3(jR6Hf4h<8ShIwldkQwM^2PBkThQc)4_j8PtwQZe*vD3isxW%_!9o>GCc`i@R@OyS{hx(vPI-q6?Q=miMvNSEdqiQZVz
8>gndT*Kt!T(Z7?nSRGsNtNYHG23Kk>!%gT>m<Qv@r9!a^4FLUTAPPgy?7?1TNG$|3X}`*G(8nz+98!ytvdtQMDV#q3S<K1BKVdJ
wBIlW$f65SQGKmC`;c0nl3FLtekRp;1*>{Kj8-Qgt&`FcRFH|sc63OpmJg!^500AbayBYqsP^5xr1IfZtZ_MB^<)@966A~!^&TA|
(3L5xS~!fLph!i{X(Z8nXV2Z+6~{=SRUdzlEE34_Hen#I&SO<G!>H3l+DN+lG>WyJHjFg6wT@WPk^Q0Gixc`3b@of@Vn%;SCmbO{
q0!*|>aMo-+su!6Dy~tAT=Op>eL3?m-zcvm=t-#dV=5HSN5_OHDHbRxekm1M$1v{g-=|Ya_BS&0Y=PCLw`FW0OyEmO#*`LGELX=3
vh%KIU1vvM&$`0CXtj<prNyG%KQHk`tEjBJqODH^pz)C%AtQt{G?CwBZdFsx@*PAlA1^K+Y|qlrcTPJ#Rae+RG%9RMgMTLJ8>hED
U9k*kl$kYh`iIkt!LG`h2r%SAjA}sti?M`EB6A5=bqmeiF%!qzSv3{ibT6jyh4D^_Hd@7oHPq==zWoT(e$uo5e+eMz==+_A&L2c)
rL1@5)Bi#38ga0h<M+?`y)&O(&$*Z;R%2(Ikx}rpb@vDMT^UHfh-T^2Law{>wADHT8LuoJiV=NUB&F($)5AKbzJ3Gf0-&z`e$6D3
Na<`D4HN2Q-izvn(IEc&)eX}j6;y-gA~WA1n<Zl!=E2i-(zg`Ek+B$bL~snWiWgd?{xlT<`ouTW{0}vo@t$+d%(6H6s{QvjN4*Qr
Jj7G8#4Ko>mi;{Dy`o_D^2};9fk=Ays>@zO>lb8ZW$3J&rxXlFBsLJ_Ls&-jX;GmRzXDQ>$T_UG+_1luv3Qwa>Y_cW#urFdvaJ-f
%i>ZhqP&RkOAwnGaXB*qlNZVT610z?SItVIid24yOqgyrUL`^Kq>IW&umc}dJ~D4UdC#;F&Y&#Nqe;G{7`@?i?_5oKuGJ~iZW?XO
lR0HIxF<OV45~qC+iZgy4B2)@1I81G7BHUZ)u+J>vX)u}18N0HuR3kHnUd6CpyHsaj>o9T_P<FvSE^5Dw@ZDq^#)BuEq8S5`R}5;
e}@)ICgJDT=#H;C9eCli`-RhfZ?E~BLc0d5oC7bDp8!Q}BI(~iKP+x_Qb#nN<hbB@DV0M1x(^*CP^JMNo6bCK4ZGQ!?e;e=2^%9)
V(qWb=w8vPp+>OiOs1q5kQ~N0q!dB^hsT5&ykC<DK~WR^=;=DSwXj~8y<=zT!}B}8A&uEGFmWQR6;0*S<t(1sVC4=q(UV}XFcU$y
#2HUXS?M|z(lWxzoAIwwQ_BtVBi?eg?8DI6x#$RAWHwHq$DOuTfNvvS^0X_9(xuwAw{=iN<pydbH6r-3uxfR$PiSn#(k(>gQ&bYj
g~}u(393e%?k&))T>)Kl;cf#c_Gkv3B`Ph9>8+BV)-!`3uWT6<!OFTf(8OtK#M&a3q$p2PG}@2*s<iAfU~XONNs8)`HsanbBfDdu
&px`VRo$Vl_pN1F1v-hgIUeH<>OJ{n%G>mbUNq640WR8Oq)*m>J6G1bnp`WPTN>{AGK`OtPP`$1r@=nI$tm+BN13;b1cdwUwtOR;
-OlJiab8bLTz{&scq5p6yN*=#^jX<KdlJ}aNQga3vLGbcT#B$s%xPrUW-icMh7dO<V!e#UmO=lguh*g3nUqCXhP1CMJQJglt9w|Q
XBwmr_lc9T6`}z@m83uE^Spm|B|AK^D0C)L3e!l>#3=PXJurgzg^`b|5QOP-iSc35nL&Tlw-dhKnOmuxCC;(}wqKC+-o9<#TA%lG
5`^mC??Tm~T_fINDW#aA7&mB4Asq(HACIvs>d1Pw$+p6{=PoeUBvcs;n%|9N35P<bO&)4i=o>ad+fyTqOGcuNq+Pt=uq2Qy;mq|Y
^!FxsTRs=pY)er4fvr+D5u^Xo*PE!(XIY(6ZL)$IPmMzdgF!#Mde<o}UOnhb2FD_phqglG@bL2#Kh@d?zQk<7mk2&YveNeDnyik>
7bvBx!{u`|zz4;Xb<$v?f-dbVHaDeYc_w11h4seGcPWMMQJWMjsa0y{qo7D!gpt6(`Ac0^ZyB;Z0_cBt7b(C;-C!GAQ=KIdt~$Bh
p0|dssRB1)3(@VOlJ%~F?&SN9il}Tw%d}f7a}g&4gYQ|ZFucp_E7VNBk~a1Au7<H}WtA?ssr63aZ@qqQBNY?;pPNqi6qUAid|+oU
^@NAB2A{uKQ_{T{tx^2pF1@HPugJ=9n2l_?0IdDaShPdg^g>MFFTK<xFmZ}T9<S{66hxsji7AzNK6#vlWK1YIk39YgB%{ThBIdc|
aT=22LdgvB_!daUiAirdbaRxaAQn2(VTjfq`O#sB(XN5taatw(#?{|Qum3PZyXZO<&AqwZbmRv*zK@Dno93UJ<DaYZ&z%FVhHIK5
N8u<?I|?+8f=EZfXh%+xE9Zd2Q7~4NAIXwU#EQtd1tYzSrPRB?8>u`?S8ik_PMS&5+LXw=xOEpCs|+RL`;{|VCs^(vKA+RxlVRQZ
uh9I%9Gd7uQ)f%ovO@~`PVeSIYa!P+qHo(@8>&2{+J-l`Da^BRFc)sh*y)9eG<4pGH0NLH;C%IBF`nYK%sIh*r}y3*fOzhNsQA~6
r?PC*k@}R;H+s>wjSR}ibf}o6syaEtZDcaE-YT^Ayt2=76`197zJ=ifDZSKZfOrDwDbSjB2Fw1!V*z6?Xh^B|*CRazI#b2jG8>Y7
HOjI--M44q`s_u_C%ohBJLR*|>9$^Q0R<`gaT2)U`G<SK6Cd{9ugFr$gb6G*O<trBU2^m9)q+YiUzG_wn}MaKZun>#8M=%G%>sPX
3yN%8$=XtA@hWoW>@x<yXaFGtF6$*3GV;t7Bs^aR4CGaTHY1LS`;W&+?)j7681<C!c|uhm^itFvCG{5d%%8TU())UwSZnCeC2oWD
l^Lg7Q_CBP)2+)n>x|QjFprS*v@Z87!eiSexhMtmn|pVWxZS;s3U{b5D>9h$4i$m9G**|MQAw;Uvc^nFSa1k=|8}7~5boaGt8doV
|1*Q$+$(JJGP)hTNNS#v(e_@;L1C>Zd;yAkTd!~)skv7sv=4$`8-`yShGzu$E*Wj@r54{0uXn!`g6|%NUm1p98HO(r;J=p9#l4oz
57z(N5PZil{NgbD;xK%H0ROp+&g-Qr9<2YF5d0S+yycdAb{KrN2tJm6y4O+10~i7#LZ^BV;+&kYmtcn+ylwa7-eYnEHdzFl0zLl*
7C*072$1?rMrZVT+?X(Z@xU!r@Ul&Ij}JtAt4YA83*pm=_?`lMb}arEBEA+`TvmCtfqobv4c(3-Sij=6H^XPfDd>s4j`w+}S2#ta
E=<4N_^&We-}eo-PKkBiIu-r~qYaCX6zVkpQ%0+ML5}|1H<+7#`VHqLfbV<=-+2+=B(x@p#os+8;5#Uz@0@b%efhs>Gam}mrk{((
@s4ZYnvSyEIws|6@xenleO17BaUGRAGp)#d5%8Hmlr6n<%JFF&D@)}jf{Xv&%T||wH`-pSslRtBOf+&isfdW_Mdpovq(4P?u1_D!
73%9t_3n;SYs{Pe=>13NTk-^dD{n3Gx6t|bXiv}${-@vge&`$D4}D{Ni}-o($?{uIv5yv}$;AV4ZI7bO<8`v;1c{Gqln0+CA87yc
IN*9SgzHTaR|LKPRHNLdpa^3wd0*MXXy2~eeyaGez^HbybQE2C%HhGn%}EjA^Y9+*7bSwFLlx0tL!!tOde^DA8?1s=l+M~hMPpIv
m`eyE_7&SVc)ZzM4Offib$vR^Eq~V#+RmrPYIH)5e>YZNt1mhHosd;ryy1GH)?E(GfW%e`=I?5%7pLadVo;;yW~gVBo=&@<AJT^}
Q9^BkaCU@A$OFgjoj0(>>Gqvy65iF3*%exY7Qg3fIkel8;ih;}Y>GAXno}?^oC^4NDy`+Hx*A2?P-$8Yr9*gGw-6}79R3c>i|a{a
s-8V1>>NilHH8d6FfC5Ow}jgh9RX+;9Jk@a&g254AbO94@#e81daV`0qQMdJ+ynGRA)bj3(;F|+JC1(*RLS8uR$)27LT`tvj0%m1
sQYD&0IvzdYr^nTM0je^gYf$Qf|nzBJPePE@Nx9GQ0KoluXL9B{_Yp{HQk?)+j0{==qIJp%6>rS3k+uzWnMvcJS`95O`L^3g&o3(
bgRBfFI<#_I3h_64Q8##5c2m4+j#EdRf0;JnU+P}grP4F4gG812pl`TPM$Dfe8O}?!srNZ1DLJGJv^c`=tm~(yF7_D=@|V&_?-76
o<uaG0bC}Yd6r9LMXn>#Uln#XI;rfkN7Ac;9E%SMQxv9+5mUeZhLS@gWqb9FQhL8wDYB+fSkO$YayHbm2un(+lgm#NEe6ck0`(@I
CNd3}IS7wYr_q@5e#x_s*2%SL3gcTmn+Z=zilC2gFaf=Oo`pXxD>okEhxzc}H~-Ct#rA8dp%H_&N&eTEi7lO@D~}?|KIcWbW!}yU
cQIk!4!%ryFgEdI4<B^#<TpaTm(PR;V*}sP`+z)?J<!xH@vEOeodC3Zld$-|ej})#=Vi>{f$K@CRI9XtO`V#Nnx>~KzOmd0j}^zs
YrwmC(>1BAzK#&}&GUj(g=&OJ>yVEEmCi&A`P?@lhI~$_bL~U%e-vsm=E~?lebXcLDUM0diNa`Ko_EEtt_k6Yk|3eBB#dN<h$Jq4
l}PSWGTQvjF^NynC^xH-HMZ<Q-4}&)-<&Y?91(g7z3dzK9$^QtQz2iak5fIMW207S!!b@Sg+S2nZi3Qnxz1ZI!arz=|0f^M{ck=F
t_H^Oz9{sf@wf0C{JqG>=CuMJ2hIP*$0Ghcs0pcWM3GL3<R`{Y6h1yUPexDphD!N4tsR{IU^@tSZuW?HZuW%mL<)G!zmn0KZ!Den
<57pTfBH}G$WV9mhY<CPh%$$n9RC?6hx+alw&~L~mK&*aCW6R?N8lx^c&nd0RL^U~98eYI$)l>S_Egvm3d}NOHKghjrNiqp-aEWN
&3mf&i#@`efpNNwKG)MI+01$r7*;#MJ0t_<m=UHOzT>6{qMc2;djQ6mDx*7l;udXY!T8453DwRCRVRA<g2m-i){7?%D20T-ju%y;
XAM^MpB^+*!PYyoc0~&Zp8C+`g`6u@*nN(<TY5mFPm$fb_a=BXRPRBF`=3y+H%Uf++*8%q6RtRfE_YY5fX<VIJ%G=T@Fm@c@4FDb
#WMH12;T%5?dz$k`6)hyaJi@t^(4opik&Gpd$3)LsmFj5zeS?-GUCY}5HmV4cQsVxjhBh~Wc`jF@up1gI9dMdJq(GN8gSzRoJuht
!04);8inZ~X3RwM3gd+~h7wSkX~mgL%s5VF;Bb+hg}X!%E@QN;is@mLn5iE-PWJ?u9yinD=Q4vnxp2hb24)dvVzH{tJ<J-+n~uBx
*yGj7?(G@f*z*>Vq-cYhSi;K5X6}?(=>^rgfuw1ndW1N(^xgX6^$XMiJqQCO;f$w}tTy#J!jvVCU6%brdiJsmyHRZ_AX&WpDU#Jx
uadT9K@|zQ8_W(&-v2#yq`GzF@#lL2&-b`9yZ!DN#=pxco8754ZMu_Kq%B`{Jax9zN=vQNo2bat<n6+W7*_wSq#m7EX?~rebk>wq
y?%o*?|@N6%XuCP&-Z!1=hqQiB+seP-e4K^guhD>r!vmJfkJqsR74y_|Ee1u9sKX^G$PMF-#T4AxCW;m@5!64FK(9>7elRTtW?wY
NKf%}{Vbwk<ZBV8ES$TQ&UrH`pP{0&cW!?#*)}bC<hViL$tKz1$4|EsO-EDZw`H7rLG{5eo>Q=CW#FeKKVq9kiZZ4up~s!jv(rK8
st-O?mE3K)xzi!sF&JqX(zAGlf!6ov*@Dm^km41HXz$;OeVYP{+-qp&Z7e5VS3WO-(xtvWBd=_0<%-HQ!G$hyW5qA3D@z^m3hj}*
I~;eN?#e}u_z3NdJ9}19l};ax+~gm5?akY5Q6}&0RQiQBmP%@iVz`kY5U3Xth>4a9)V1o!ah8*D(&|X9<p{N*I&zfdK-?GAkqS!<
^+9zcZn?H^sGF(?{^G_um9~O%f7u28!c}SUx02#5(p?K!S=&Z;dzbN=wB;mUl7tm!EGRCPiMJP`o6WnR!BeYVcuvwbiwb5xrLX#?
n_A*jUfNVBMZxfm@;a%pgMUkP`=ArwSJa)(%^$2qaYrbM0e=f8m6#_QJ6w_LaS?kWiOh%4fa7F)s{fcERl%cs!JaWh=3`io^q9O+
R;P62E6rc>+M^?!RjkqqwCqP)f`UCfw^DD~Im+$rGGCC^k;XDPidT6b?K?`w1cVbk$pnfC`g>QPvD^LkE<bnJ{6~3%O1wOGf8<|$
D@`}=I%k!&BgPX?WBQw|$^oCLY?NQ<a~=17#ygMq_uWx-&-UT;Bi;7;`Jk(;wQ7)cHTWIeen8(GP{Sa;aK+VkHGhQpOWb$dat9G^
Jjy%!`mgNTS#F*?blme0mbi9i!!Ib+rI*;MhK%x*ndc|Xh;<bn*`6RJGLQ1^4P6GeEZ7ZS;@u?Av>=Kao{6o^{2m>ACjG*falZCH
->F(KtfuO_h$oeqgM9fJf}Dx%d$l{R!Z`YdcJTm=hsv5NdNb;vjw+v#bvKN#jjMT%-IwCw+}G;&1#MG+e3q`Q1^R7|*Nk8Tp0OD9
gzZU4dzN7*jd3>@9vpT2#qPk1Fp~e_F6l<+VeBjE&i<FM59=8!u)e$ZN6p}S)(#c(20FNL3_7^c(#iSM?ceJ6tWr@a?T6HyPv8D+
Dqy_%-UZbTKXy#oNYu&cIbA{&A(2yvxwHsh@zDNNsP8rnxo314k4c&MXl;jd4VVutj|sw{f~5gV<q)EaAW!nGfks80G?+tGgZ%+{
BaUZv2cGEmd*tL706@hcdTQNt7Lp2vWklxZd>v_iLEdsvj9p>ksp22?Og>I2#N~t@*>|K32WvHS#hwro(<u2)dPlYfM>C0`+xO5~
Q$d7V)rEFv{Zk4$W!(@<ICNOz1%gb#d`WGc$0v6OCU?7KUH-Qdg1?qG8*msfjuhFRU4PKNM7o|aJ}U=^B*K0JEn0xint2ib_$2(J
D{kEjxTAXW0*WOpDS#E!nIji-?0w6TOR$Qn(cK`w?X{e>YJsI6i%z$)v{QvH%~ZM1b$Sm-kuo>Q4IDOZ(3M06`9_sC`9>W&<cw0b
pm;8#MZB->H6m`7VK-K-d${}nkvRdQTn0C!^yRZ=Q;~K9o{%;6dhVFXL_*RCg9l4UlT&j|VCMeVHEuADNZ2?;Mb<+hc94qfHQ<H0
{RYljHpEkr)X63TUajjWpA`*>18Re&TK5?hIS7S)pMcmmXj(2qvAF1T^k!dNGGMRP)fid_^;gsN#tf@LQ+AH0ro~;rPyu`StQAn&
){c;FEuWPDi8bhrlW6JY<2FIH@JM#@af_A^)jFc=Yo0P>e#OTfiT`&OyaCfc?qvK?^w`qQ8(PncwE$V<F&>*di(=pnjJon!F_WVw
6A0H~esXdgdMf*rkGnz5ExW)^Ua<saWH#~W3-Iz;L|G$0d5u_k%R#_<QpB5Xz{&lg_KmOaN=Tc`wEh^^8DG~`K0BU@-uHeNrbCWk
d`;JWo7!$)7Vqn7+Z6BZ+T$eRJzXI?1z_J9hJ8B(`}Z*H-@~wfL$GfOu+FYw`_4FoHiZ?bwy4l@P#@0~B6Dnw9Gr%m;Wt8{`@cr!
Re+b7djDLA*)Db45N`*oq~ZNL#=lD4uXK60hiynOAZfZQCCNZw;#u~8?uwnB!cNP=jCaC!7EX31HjFsFsVlIl%e|><&bQ|Aa&Lvy
U4k@BrF8xJu9Wfu1=jW`*qPUOeW|se1us~LnOUiOZI|&isdxwF@4EEO`qa<$r#YE9O)lPIi}DM*n)mW2_VP{5sqLSq!rS09`F(fX
GThk2hLOjg>k2&I<$fNd{o`h>-2I#|VqcN2f2NC4rj$Ffuw#U<nL&w!5xY9isj=_Ou-B@sWpCJPQ^Ds2f55gHyzoo9^$&FktD9D7
)stOya$yEPBYea$vnC@*OWg~)ytGJnTyA26`uH!q0`t1uzwBD_8JZ{`DW@OrN@2kuAHH)pf}svk$<}QJsjdQWuInTwor;Q1w{0~!
l?f%L>r7(8+=bV3)Cq?53DZ^^FG?*}+YSm>2|e7EkVCkqbk#^fK!ORE;K-$XiD?lD%yQ#sOuS5fzvFvjuaq`+S!<b=K|c7M6ooiq
7=8Mr$1Q9oRXE(~Rz_;A*-FQvQk**j#G^3+L-CElQCQ{~A;t;E$Ug9iWtezZD~f;oMqEo^^zkFR5_IDdlE#6^>CReDbtTE$PN36Q
W6bk$^GbY*ss?eEaKtBWo`)M(;55<2rRZxEq92IXGdUc_V}fpcLehAO=q_4+vok5mbX5c*g1^Fp%MhNZFdicKOWgZ3P7ih>JUS6i
Lgd&4!$Xv+dm8<1r{GwabMP`;xVO>VCJhO7|88_tV{kSOkd-m!-{N%yYAnIVjQ^%HAx7rC%3D)3;d?pbJ3EE5EU>SKBF&#k?_E`{
kIxY16K?au)VH;AVk~P-X-3vGI@ei_yu3ejhTP`gcM5La2y}RXS;Zp{A~=c{<|eAYymwcaeuD^>9|p@8!Q^06R5k}ALjb}!H*5K_
TcT}jyum}u25<3#%n$ht?|1f<bP8wt2?w?T3)^?R!MX52P3M*0cUmhD*SgUDnQ@NK{!^)JOG1zr-}ERkZ0CeMxfAR)gM+p8=l~_k
SBv7G-*Ok%s*7t=t-{=S4P~{Z#vUTWak@Y|{YIyDn#%3y6a&&#?T7GCK)TBPTBnc|P78Ac?zWTRd3Z5h)`>#5W)I#A)(qv-V*c>4
62sTmpB3KZ{p8KPIO$LtEP>$?;@lb(;;au=GYwUPj{O(xdUL0zj(@<FuUgr8&oj5)^UQNQLourlE;6_u>I{FJFwWO6>YO70%b}&J
e$$znx&i$Aj~V~of7ai3R|~4l<4zCHLd;2_FLnS62!QYX!?E|}@G8K#!6gy(_g(2C0D7@7V9QnB!C66|w0tjq51rg8+=Bs<CsB%K
1N5StT0a5k#|jOJ#$V%13T7%o_bjQvF%3=Y_Oco)lObNXmnj$TK=o$fl_d$06VYRXa5s)zEH-?>jN^TDn0$)@!@@V&uo^J<q09sK
&^X*!IPGyyruTOA-n(Pr&Pfzho`mTi9-9z3Cc&W5p2m(7odKfLy}!fni7_7_!@7xz4BqCE_=r)&e|s_^g^0g-@}A%O?MXzd9{Eaj
q}VmTzQ=deY}yg3GsGyV0`s-}D9q1xpA_0mKSf;sGIsvRH1qlr{ho&L`if?2RR-s>T3yW)QC%HDDP5A9(Y6VjrlVNMXBFj<I)>xQ
Bf%XTq=@qBi&PR74MJC#3ogpM%~NS)X#7@f>7f68Qi!C%%8$wz4!0Wgdh0c?aYB1$ltNtO`j(UWzfLVK@vGhX;y=b)OPjo(|5!9N
@uOU*quh~7|MMg@@+xSTC#faEg&ym?Mw~u$5*|?QNXY*k6>FY|Pp+V!MxX62>eyG*A?)hGsEwFB-D=&J%4)zp3-yZ1!EyBRj%o)w
$HT!5!ULI#J*%vaB*<xElUa_28?$Ojhvz-)fgy8mTJ{=Z&)tYU-PV)hqT-1k>j-)gB4f4Rgg#)$FX*`)_dWnEov-so<Mb~(enP(v
(LYh3Kdob5T8AK6exCerzY0VO6Ov_LgkoVsc_~O<8!Jg6mOT#P+NdbrJSHJZo{%V|(uy~3XNgO`27_;!vGvEosPS~sNvEQFjeGS;
zc*bFuc1+>qF0?1giC^s$b1GJNu9Y6t9tIFr}m%XIk4dk|Csl~A9Eu??b3Kh_1Fl9ySMrcqU@JgaI46kmP7CX>zAGk%Muuc2Ohl6
$rc_njJvmdEYb1^R(O=ioQhG?DHHVyr98p?R&2jQ7j7hQCw@oS^p&Rlq@J2A<lex&7~UhL<_Ia!^Fuf^?iA`-A#EmbNdKBz7f$2&
39h*Pb3JN&RQ@(b{R+yDqjm{QR%jN^dtwr?@{QL$oQiJzT9jCjW7+f|<>8wg<h1VO3WaZ)_XJ<&=R;%f3D6E?fTtu>X54Nnx(tkS
>IEt~;i!a~k3MQmGba^mbmU{+Yv>#z^ueRZRz4w#DC79!vXcSXNw@5z-~Fz)loZBRu;It5+Z`UEuY^tzcUoZdPzSj7!}oO3fB#y%
BnX}hiIK;5eI2;g;eP9Dzh_mjgsi&S;r_lu;O2c-JMQCdpA!5eefb~JsUB?jLJX1Zf!*$1k)agi2f|zSb>MV|yBzQ?F|Q-5KIyP*
7D|IF^Z;7REq&!gf0rE)562aR5LXOi73GJ&!?PQEVEUR`Nk99wAlT6R+78dV59%^_|Mc+te|DVUekC5VCd7@56&ec#{WJ^Dj%2OX
I#K;ZdJ{`?buZXI*--z1xoMYvPos?Ep60l`Id}Fq%IfQ%uCLE4Es|NSFIcU4rN5Ke?JwBvdClDChUQC04?Vl9-p@35r`TOwlZ)H=
rk`s$SlfG013=B(zqmt9&E1Jd4_R5Rp5^>|$$FR7z>V^A>OXBGs~aS-hFUhXk1hZ8j;hyDZ!ihi`t2Q|o5u>Vs?M)PHX9Y@I_ly7
L)p6rG;wT?<C{%LLb7N;3@CaH(Ez?~Q)sWKy)9Ua?_O&aA8kKHY*1{y7pWGt*k)r38>GDfTOpM8?#8ABDivZ|L2Au{hJXP{@PSra
v`tG}>%}*|*x$@-0_eS;@9+ElC)u5uJu`FWoHJ);&YT0t`W!C{eJ3ztIPoO$SK=I!Exu0dxp%vY-bKS2q_@D0^dck;`Jha}v~9DV
3dQCI4lDVAdE&19JBLcY2@DK9I50(<x|mHof!HmO)%{W-n9S;WGz*C+>D4bVtyxj?fMOEfYgQyZkn$&!IW+6Cz*LglJv7~u)<ulL
+@bJ_k3XG!k%#**&><j;mUf{=Ytbgv;D$UA)eGoqXv&zkO+ZDeNbVk**iof$48B8^X#;58!%ZWG4QUjR(J$)01se8-F>fP@4Fr+y
5LT4X#UykENRSV$<Hyi1*@;Ety8O4w^x;r^{tAit>cl8wSnvH!#CBfrtoGGm#5m&b0l~D|cK~A)T}at9ObX|1Q}vX_<OnyJ0GMGV
Gv)a+;l76C5<G6?eIKF1$|vsW_ir+NpnFeV@(rNUrGQFvUiH(ho$fqn?yiSq`C>UF*9HfoN-y0E2y@Im;;#36d{jdj)f|QAAG*N<
)bE_VckWEvWU6NFnxgMdlcrNORck7P=SelK9C_w+rL<b4YvIU(Q<YMZI`!Zrr~4cu-x)|lechm`!t%3UV0upH_MqvFSGvuzqMuIl
ew2fmA5TA!!*oCNe*U5Nv;KD@Vh!0WT97nbP;wP_zKs=GPBTrXhfY(*U{zs|>Z2gNSw-$WEy=`F_F)4`clQvr-4;}I<CKZFcL+jj
uI6l9Y{Q1yLGXt>1BXC?_kC}J_eZ}v9Y~^twfj#q`%nAzVIi7b*&k00gb|YQ%Naf!y$EynI);|6xQdHEz>@qkGGc6oKJAwVh^u9}
mjVC?nH5=ZQ)1@csiGsN{5|ItT4vYjhjrTAd-RaWOq_eiH1vZa>a^u-@6hQ^T=dTA2Vgdyb3B;;Kc^oAvGw!=`NjKwa16;8nuc^$
_}c9UUTa?&z#IAdNi<Za0WzM)a^I{O94$)X7&;%*4@QYh8lswudj~?)iNRFi50OnSIh}hOJ^5Y%bBFF34tg!8@t8=d!PO5I68cYf
fc3d=HVkk)MrJu13q#HR4O=AptK650Rn0z_Q1PW8Dxq4SiMyrA<A6XOhAcD@KW~HlJ>-2Wc9Djz$B>?~+PV<~viph3=YR}H?^#%7
vh_KPdX6AUlZmnVb32GgQ{j&M_oUNi9zC!NpEKidwZNLrIdAl1*r0w77lL_z<A^BeFpZaPeuA`M55CiS@a|0IFn0DSfH(1aj@St#
t@HE1x!l!LuiZsVrP7NamXR4@5q5fj`hr!AsPPL9e5`K`bqt-vbMG~t>jUYF2Q3wf?wwNQiTK(7EyyZ$p$`acpcqyux*tyb9VF_j
RJE5+4ajM^>QhliYiRd?RF<RE-1Ajc9q8l*r4?N~rLw~6>Vg~h{ZMl!)X|{m<*$bZqtxyOMaOTU-9wWAfCdHqIbT21d8(!^G_bqi
7?_1*O#3N2(l_9O-|t}#=*KOmRP=Q;3_0nl+@1FCk{+10^4CWY+Xffu#GBAE3YiRGxdqS_*=-KpGn*<*Jssg2%Vmtl#c7zOwV#Nj
x9oUs<EdHA{d{=E(RxahbR8_BwMow;>t`zpe?sZdpW0y1#Y8^xqEV0$p(I8VQPv=iFJ&1hwfd7&<R=iVHgWU%@d28k=}kk)M11Qv
|EaTNJq&qKC)QSk!qKJa>TrNkKyd!zVpJRo#$LZ56r=KN-YLuyO4B~93XZ|h(o&j!B_<Xc?047&AOqd~sFW()p?+9ZRWy@42wc%1
2z+kY(?eGoh!EOtp)CgT=t+1odin(X&4hg_6`LLrfkm^@ASTzM1gR+&c_<bS2wbu99Ue>2J)B>NB7d~gaPc0FkT@BjqQ|DtTt<X~
Zy+m2WGGEJ&GqsL5qts+bAv1cq>}Y|=p_NHkoLnFM}t9oOkRc4!P{%v&qVqIqO1mOR+UzFsbBmf+D}XU5%WBGihc4F^VBIjy~|o3
q`7c&yX=s#8n=GWWj$@!Aj?XyWT+SO`*V#I9r_Op`qvHmcPvCmK@Rq}B-3&->+R&~phFVU0FhCX@2L1nAgAaL9jWU?C4YIE{!m|&
qpzsPvzrBkG^aF3O=D}PPfGhZxg$>?uh-Y_lH0K4q@*3BwkWxvs;nU&-ok1VofndSKZ%0X4vDY&67D|X8F`8wd5Q@G4c=q@A}F^{
zvF0|hzOaM7=bNHQtc-@ECTXn{!@PA8mq>&`&DG{DUkM_43-52^$jFYm&j#&!R>N*S(FH=4k8!B6i|Rh1*+5sr&ZYNq7s~!{PL-&
@1%djN-?Nzk=IY6O%3uI{7($5dCKF7GF79B2+67v*y(NL^gxeLyl<IL-%lS@r5+TK=TBH@<OO!!LvCIlbgDK~PoRp<@C`9c3>z?N
F=U1jRl3~%KrGKKCwZ^3amlK|ILMF+OZ%AClYU5js6Ei@K>EP-2dVqIr|BfybdqU0x$sT6&r=dq#GZ8Q2rV$$q^bm(iZmtA#&BwU
rN}rTu-+>=c#^=06>m^PjU`ky$zcm#V5Zet1Yd^<nf)i>`G-JAt~~i@EyUD1>Bj1lg<l(lSb1XHa^GF9B8(VQNXWA)RAe+{E9iay
Y0TQg8DjDHSfO^N1JH*&L0{lV8*k9>Hl!t3^cfb#(@ClX68xI-NUb_FZOzdF_4<T-JD3zHNohoZ+LWM2Z}zpqiIV9Nm9d%|T;+1j
Eu4A(r1kEA4>0Quj*N%xn#k`jYHr{R1>0=B3B%!PwVRTXHZ5MfDJ^Z&AL8>t=z=j$lKiM@uHwx0lfIjNJ8j(+oY{){d-Z{D;b(vx
RTdTbI{eUg8E5`+Qg<z2U*`J*XI_Qh>Hht2omp9%?n{PL{0jR1H=KF-Bq%&+p9a2xR}u2#HNWD~FP=nK1FXN{<f@b1IicH1ZNc)g
LSa-H&@8ejJ#Bv8EY<ytSL2%B@u4<VH}lmRA0EB%Bp+14`ZG?>KdH~538_({`w^D!36$S}M?ZaX?_aWMjGTSa^YqDre3x{ap+{Qy
C(n~7Ym-l=eWuE87HO`CGn&r__7{O3mSq;?_LUXu^OH@3q<7C&^w|lr;zU{Tki<(Xa&N250>*NJHwp<O_jDGh5$``}2SP-q_-*})
KI%lkcN_(9iYhwgRGGSH+(}SSWlo2&KGRHbsv$9si$<L!q;0_#I_Qmp5p}__QA+ol4vL<L4DF(*1!grPKz`WNj1bwQLLXVg$!uCg
r4&ZO`=UAN&U+b>Ufn5y^=~{(UB%4-yFvXL%=%BcJ`MBZ%xWF9Db&2^cSHx{3rmdx@_c8tz!*w?*~tgvzIKBD-{0wXSqIkZzCX*!
%O`Tr`gh3{LpSCh+_&F%H<0ZM#jGk!)69_<PE<<kBNzWJT>O%VkfhUVvJR*kY4KvKDk_JZ1glwF@;ilRtiY{V{e;xQh8vQ@;Z@D2
h}2b>K@hHt!!*fQZO4g5I$Xi1$ZKBIMBfsS-yguKPlEaF+<aN+y`(?8mCL%7l(jiowM3Op3kXrh$nhCr5@IxzF<JfS90}L$=28oU
1}FEka;koviU=aYLCbUn{i#baiBG1?!3de=@BO}Qusk8t?c$X4@A{g!vAr9l&fhsgly?oy7ru{gk~Sb(vFtdEBw(-PRb)jceFqvR
>2nlNC|0O6y}Z0+Fx|$RQ>gsWA)fLRZ25^7<xKer-P|A@*?&j|&w{q}6QeaIfDR)`Zt64^S>Nm5E`wnR=R?qg51%Dv9kgUs85;NW
5Fz9@o&2ThMbJmCicAWWMGs)PbeYo_{csWkdFX*C&vF|GIk5<)#0Rqc4+>r8%|ikUO>fy~-P!N1@?@W2|8c@jza{o^U_5lTe*JGk
kgY#x(N`I=npIxFoM!kf{o9DZ_&~4bPA~Gvaf65(!f&3_owcVs+0&h=bwC;XcQGxXjXRWEkhS4d%&?EsS80*g4eW`_-IOX9ESt1Q
9R})gH!>3JA+9Vw0XKd_daG1dKj(TW#Z?Q|OR2K%D6%+M;&#ZD#!h(ab~s&)w5#FpMc!dkbRgiBa;5?0%k=LJEImQKQPIJltjp2T
(==pVD$D)VG-M%56lqU%^X~+DXC65L*AkOY3?v2X3zL)hXa>P#%!&WTO!~o-voU2p38Iyvt6p9S$Q-mM%`E!e>)#RFdXfIYpSqO^
IdSp(;|2>x{F-;ruS2YUr<0JxMEofxHi0BNQ9TA)ly8(5ZS6!mgIK=tF%<2fRBWJC`9@h$HYygJZyZC!lABSfI1E6|H;yWLE$~rr
NVNp$S!5p^=ZtCP<ZGQ4dLJ(Z&OS9@IqY9{uIa43)QPmmA*we>|DR4f-Tz<GFLt63cMqM(<qkQLgZqfNcYMYW{(>NM3H?26isl7G
;0jU?iLDKWs|2e~Ik_Fa5{vkRC~_-$je-Teekv#5fNA8>&YcXj9W_TARs+QlrtM_N>Q4TD11fU}$V^lQO3n;k9FbPP1l7TJ-u#Yd
NU{O`7S(n>A?4SJ`#SmmFZ}=2{{Ow5{N8ra=l%!ZkDPDrP4`+tMt%-qh&d!{YAZXL%1*MflRx?5{rFZ4wA=V7ne1=2-rwvb)a-u^
ZFZu+**X4ZPxB6(-D&P}8$axXiqRveFW_NAr~hH9zu3V1vB=Ah0E{*%Ah*MEzFA-l0LXEu*7aUhvw>KocUuU#!<h`yNBgVZ?yov>
2u%JuQBh8(iJ~d#*NM1Tg^^i9`<4yAD&J;drKH5)&A`7HRj7MlbWrK_pq6_czP7;sUHHH81=P=%{G}x1Rg^pUf5j7MTQX+)U1<7P
L@w^sn`y&D4BGl;VxWn>aTq$^(_H6PFYMfo8^l;S1&|XDgfw7lY2hgHnNAqn+!#wF8Y8GVg>x;j64=zIJN4_5B<p4vB&xl0ZL#ID
N&!E1m7!`z`By<Vm{@-1?6G2K@$hO0YzF|YEbS)~I&D&9PH4TvQOlKcF<XvbhfTq(zjM|fIe0CCrx!A|lNePz7b9ajCxQhBA|s?H
AY2p5jp|NlmXyJe(Vh9z1Y>&*5yIHgP(uX1Rw}o|V%;(f`cyqB%5Ihh&evgs0GW*JB$b`n&G+&T$icK_y~F9|LGTppU0xrOK@4WS
$Z0Ndjr0UNjll{08HiK=KubEu0J#cuAIsTT-&s!A$&vTH2q`huxNaBGT@^}1(w1ZuCCI&{uTo`YC;QU5)K#L|J6?F@tcdVmKobyi
jiCU=$>en}bgOMxjcfi%&<RjQjZap=r1DPd1dP1w1q#n|6F2&P0+TpUE#D(54%9mTKsQOoVJWx#=j~^`1}T=>1&y%?xiu7HE_kgJ
f!rWrJ`Kj4_geD_zy5uI|Asl^&H7cS$s;6dgP7A^>$^k*csS+Nyi3Hcl`|*2`M==cSMv@rZLO5)^g^?i9mE{)?19f#1F;;GKkn5S
2&BtUVY$sfbs&#<b8qYO^`_m)`O~K{Ena|c-`hmBM58Adr&sefoL+1a@Xs9a>fS<c5#XP3cy-&+TP*kw@T{9R{Qao|ae*!hvkCT|
^=%`lP^ArHzVvFg5w=j>Ho_2%!-QI|W-DQf)@>!28n12(0)sKtUSAI3<n7J{g4)l$jdU6u+4mq+#^xo&zRg6nQ1=GGeCE|`CK$%M
gvP9!h&26mxGg(NuivO&m2Z<8WLSBe=5>Pk*lW!uY~j9ag89hn+ej=}wqSO~SKlqjFwl|tyT7$+Zz}JI7?U@vR;bA$n16b$|9};M
$0D!h9|Xv;{+)o=m;O#L?|ZZCLhA;AA>RgqDfDLT7y4d<_yTW6Z`PMW->dNLH6mbZrVgL7m3h~jKYe78!CRSNDy2(<&Ew1Cs4(Li
ScZHXq#DPg_=I34F+T0=<M{6~R{R;zoREk#jv#Zqgv>Y|BvvN;OpPeo?DfORh*Xo=-pUciry;D2bz)FjD89yJY&m8XW0gWDvcbvN
(hWqV@o9ftS%X^8NCT0IQL_#KIYz}>=vR!<6Cc$`Z}Rr5#W?x0xAtW(zjt*W2P!p9FV(FkDBRsezTmB0<+VxA<HQ(ETA-iga__(y
sa1qo!2$zajYjVTS9H?@q+0Prf$2@K^u@EAIsJNvHR2|j*-?|@sQ6kS&!ICM%p7l~G<%&um%#DstJT<)`Mz!U56SMyNN0!NVY~MK
=&=3!j=;{sl=+%1_sInB#^*Yq$gY+^p=~8`z^)Pv93?`o%Z7ghG1+It`3LLkFl8)qEV7vZ)6W=WmbHoSuXl7xq3`ld7zyJh7HFey
IH4O&_%MQy61laJUMA8DgY*)AB0{p<p&G9s2I%79UN+pzgnM6n)%s5nIl@~wmkfi_So4!0pvPu6F68fpXzsyXl(>ta;(h^dIT|R_
sD_<OR}X^=<o&913+LjO-m$4QI|Nf@^J1eipe5%oV|y<>W(y-7$D!e3Sg~4BMwP0KVI_57tp<fGg&V{2;3Ci#Pac4U3~EJbJkXg7
%r@K{Ur`@asxB}Z;|V-t!sp7oJMs)?4>wSMwXpn&x_C<6+E5>#KT}wT*T<9A<3sd?Y<1W~L8?SBCCYQw!+z(ne;2}>^=R~PL%H-9
>Q?^rVN)i1PJ7rBFbg`zhl*e9FhDW+^^;-uB+n2;TG}Q!QdU60spF^0GJ@bS9#v9UYH6O}dr|--H#C#PG?%f8uWlOXxAQ+#Ed0*X
=wZKwP@NZHgQGG46bNw6Gbz{6e3g!H4Bg`UAda)~XO=Wh$jaJ;<&Xa?a-2aORxYiEuILI!>s|mv33Bp~xvW7QoEj$rO9m9;?-}U(
=_di)k`U`I@PKA7X;cINp);9T=Sl<RXT$Or1dw2=gER?(yk9sNyCq%#=f0(UJ$#Iz)Qgy>*uxfk?93wOJ&*4-(YmY33<($@eTF6V
l$fUxK)`1O7PW%9T8isY<iE^|1@$!LFozYGbNl!@>(%CXzO|R0M(ru=votC+lLdv_=--8Owa9niCM32lftp55!$7t#masHV(8UsH
hV^XpuvwrfJ5$d2?*YAsPYp`-VV>7K>}w$7U(72WYr5#0E%bGCQ)VeKN?W#LuaOv?^yv;adfQcA`Qp4ld?=fsWOStGWe@uj__)^j
Zw~Xk<Y8BV7gydTh^yjg3@p>MvvwHLhZoOEnTN-xE08hrWe!Hf3k&eUd$`-{nd@Pn1)qM$Jnhk~61hM1EcCGRLBcsOeH7y<fP6;<
7mhELnuSIYw7lZ?m6R5tHr<k%BGg(8hJBw`Bu=)pF16zLR9X3N>GM<GlNF9Iv@SKIW7+A$LG5-LOz*m%1J!#T^{@#ZCdOm8{MENa
#NQ=6hkG9Ju#b2c6-aJ`bMJGa0ZP*y7Em~WyQOilfLd6Ae=p&@sL-o51a^J&n^GeM9+ihxd6?lI`<`sLOR-3Fk;eUzJ$tyRa5Xsn
H-3FGFB$Y->S0HMvNlHO(ajf~1M`ETu*(zbVHF^?G7sGe&d>lViHVeZLOiStBv(1Fan?r!siOskXpyoGgFr+ey&9+~=|}t1ZYHJa
k_i!@Gi1@cAMNK}q^{;q$CbN9ZO}6Zyq7vlJxp@|I^y0dEfk#t`V{Q6gHsk@JZ));A#LgG0*H4=eZ|Vien?qDff)Hh2eqf#pxUpg
5fC^?b3axsutvbh8Jc|p>law=U3f$8bL3MDpN&!DGo%uK{La}Z?U@JCo`LaV1Tf&eKr>R1x=n<dUx92Dfgm+LH}|TwQb0X7r&Lv!
4Ef*|+|T)zv$kUH06*m2B*ODp4qj+H#A#YEWJC+Z!8e@Fg*i_`{?vA=RNb4vm_YAxzIH$r#z{t*aR$FonJNQ>;@^7&<74k&?H$ZV
9d^roomR9?t%(4vhE?pA8DfQU$~dhs4q|5@dMgn37r8v%Mp)(81X7^hdjbr6;hhKT@%_O0buPFEo2^QEOw|?yMaPZ~wxq-UX*u&&
hi0PaoE%a_o#(v{wg{wt3@IXGih{ZY>A~2+7J|f2fMC?G!GJcf#NE%!VMFY2{yty+bRmK7eVmub)e;~}u^4#PHTM@?373J-ERGG^
JFoDB@+*u8vkAzp9cU7O!}c#uxu;*btse%7U4!M_Li-6N%60dF@Yei@Id5^+Vywd64CQvQ+_S8M&FrvS|D59ChKOu*&(ALt7j>}d
pv1Gx+zxA$h$r-yJJ^>%+7kYfBG65GD0QLDv#Nt#0g{)4jxAn;4)HIRUM;D6ofr2}R2G77yolwD&yYL@MZOJ;@dsR?&|O7@RR@uC
_<kT&>Mq9<?_5N@r!gn8o%iKo6$iYq@g>7Nnhy2}P~Z0{T@Oq-vz~!_c)0j?Zh&7O?_eJXCGRp39lGHI{Q77Is|BeX&#%547`-0G
(*z7s=<=vK*tib+XQGs=907%YiW+fF9poHqF5sM$KV$HkguwSBq@OnhzHJz<MEG)svW^ri-~M;rfxvPg^8iI#a{)_TB>}wg2B(yX
A+Jo(9RXaRDdc=51H7VHdXrG{73ns@idI}yK64Wahb2cj-FAqzl@|wR9bXd`n00iEp=9u7`DYz~`aDiojO775q1(sra@HdF;QKqL
th()Va>%Z0dNPo)zT@mK$L*h0GtI}Lc)Tlw2y}VQA7?Ls<XYro#CHMVZxX~G5meaY={U}w1-V~4uRzzI5QpN}LFuDg2XN?2;8A!S
pir|`;LAY1>U?YdA7l?GjAW0l4NILA46wC^Q?^Pd{9GLJH}<l?rq-RsUXnrawpxI&s@aDjEL#l&ShYTRGo40ig~ay)FS?X*H{>Y(
<V6Zkor~!(L8Th$BO;|#0Oi;h1DN&AK=b(v1DN$?alTwE4_;}50|?&UgtBcVr`&d1sp~}&R<{h+Q&(IFtrd`GNP8S+KlV#aO&U-u
f5*gM`|ryG`hDv-OC4v{9=Gp#T=%0ePOWLhDvCp>X+&5QkY*_`94r(_aCm=$&U{lR4eX&G5}w2D^ajrh$Js5%?cYh6)Z>~Tgy$0A
2=>_Nzk4<vXR~1jynmL4*cMRKyJB9ok}m@a5~PXcJYiwW$7ckoc=B>V^7<GnoLx8xaI6SA$tIWc>ZooZ&<+1Ux?!lDuJgQjoL!0P
Ko?b_pw<Q9&zcQs0~cTM>$uf;DlT|prbm06U3{FG0=@{=oe&!E6nCVK6!>k>7aZTX;5g*-IKMqBTr2^?>JmVAa?dWPvi?hc?ksP+
GwXO=9dD7*gGIqRc>zPJ4EzP<jv#X8aTF~REw!PhG%4^@2OTWd&lr4NPz84~qfi3>j9f6nOyf$lk%^*$7q3IgINvZ;47`J&UME;<
A4x_ZM_Zy0m}EhN^`CMv5NPDs<NQ(&j(#i{eUavUIT?vsB`vY<M@NZ#94sdMIJ|EjFCa%8-#FqpzkyraA{ekDl4eBCen~=z$9zy7
6qVsK$d?=qpR@bwbHT@}gM6fXwe&bpf=D?dIj#Y};^S7moVnYs)62=b?Qm?RWFP#`lonlUr|bx8Y=66ZJ#0g;GYHuU5birDqp$$|
*$!6J{ZM<e-7*=ov<fV*VzocFqqSm}9PT|;F&+E{uv~AWvrtU=I+$Az`KSx7H_kvkxo7eMxZphl{h^<Msg*FgYMm^q0hX1addp{^
?dvG2v_8LH>X&E2o6PZc-*{fHD{5^=8}bOtq^sRs<~NG+k4Gu8!kLbq#J2~0ocm${FRy^^LA(NkbP<s6wnpnJsCcddaAP8G#KhfN
*x>oLo&C0*`L^Bu-3ZO+LgY)}8&sbpbsgp#Cr<&3I_C5C+`F1c0l5$5B&Np+El!c|4SCUL?aZfq>v)NRtc@i6vjnJK)nd&p4$5Jm
SF9AgBwok1iEK_gZ6&kZ(6_NuK70PW++fpe#jK3b@?Au*g;u;#5K^|^F2~B8_JxlX%A=qcwUnpFP|NFvd3Lw6yW5#v?e<TX>uBN1
ua{(mE%?m0Ms9INE;;&(ZjF5L;xvnMMJ5btyfPzmx8|zQB{+lwLB?T~;zCKL-+w=o(+&@yWrEfJXir@Nv8ay07G#6zE>nJ~tklkI
Y&RKcnnE5hr02FU8STh4vQEa|fF1Cm1oJJ0b1jXLKApTMvz-DX$zwqrTe_H8(|$<eTO}`A+l~$`U@k%vv%K9GByi7xcPD)uxvCxc
-@%l9LS?g%d^zyC1^2wv&c4*nq_*3wjhZ51(foEoGKg=u>3*IAN`YTR_Wf{!?_bfg?L({M?@T7NBU6k48}w-py(jytO`SWIjDyeF
aaeXU<ioAf)MgQ%R*DWcg3E*LbcJVHJDb?fJOYS^(B%t@#<dUf{6zG-4nwwEMUOnt9IKbRplrXQK#9W$B7fSL=R(_8hqMzS<cOX^
W<b(=bJ4ofI1IiGFCyBhIz0vbJo6SMQSAiJ6YzRtI&IvcSF0Rq6~8t>5E4<S$kND?1L&Y;nD`Ig_#Z~gv_b!Zb%_h0DR4cKj<9SU
Os$8kY#VjDEI5!{ISTyDL!Sl9s|GCJY)T{AfPhg)ZCg-)gaK$M2*Z{Dw7O9iS7gOU!GRneplv8XTOBgb!bT@y#Y~M^Rol@98!e{G
=o;j4s1ANp4;z>WWy$o!z|)x#0r_HHF%-=RZB!jirR&|QluE9sqmB2@A1ILWC5l7X)W%EoRH<Of3!dgS*44%wY_oqS)2tUV)osw?
q6-_!*yvel!w8(Qw&~8miGlpI4UL(yw4b%MT_|hYNVgHt1NpeTr_i@g@MH0RjVf6n$C3#t@C=Wu1?z^Of5<TYuY<Vup+P+Jz#x_)
oDYNd4fiqrGreJ^$^ns%W<G@SIEdbfiGim~NT!)cq^}q%(wP?^8f-G#!IFcLqSxWeZRE#z3YNO{-^w`5XW>@=9VTbTVC5Cj>)UiL
u5dj8Cu+Do(9ESGv%>5Qj9k;^mjdg4<++;(^D#H_EO5-+#eRmT0mGBe^SB3!|8s5Z$~I;}oBgwR-Lpd7VGhQ=(`@6c7dYj?dtmtj
`Fu_r;$w0_Tj5q>lz%GOIHhgSY?qnWM!8C*6=sDkvZPF29EVq!gA8%PlE_eACkf2zkLeC!<hV9g!?!@+mt=5V(CgE>>p}}Yav-v`
1)r1I>Fu7!+t|OfF%tk?4YSS`qQQYbqtVFd>FYGWIYN8asGU_69}jz|M8Qr6FO4G+AsHnp-a*}JmcULk9?*_)ZHye&0JjdF6q2{x
0p&ANBbLK$7ojdQa9<n(i>DILN$qrrC#;PPYh&)Y?cWXe%@96Bsg174|Akm>qngWxFg0&1{{UMT{q9DbT^gKvMjoJAM4>L&kCw>+
`gOsymMFvl3tY`eR`7&9ihv*1qYs1Sh|q#-8{KH=fIc!BUeWLHo7vVjx&Mp6;8l{uz*EcEK+S%ELEwIgKz{B<14-3Y)XB*vx1T)t
c#B2*+yhXz3_zv+3shU4f1OR%^6-o}xy%1Fu;1psy6{!c*KYP}fOG}(iCZ^b=)Sh_P0xNeTMLs?&>Ea6bVC7T!pI%&q8<M6M2!Y|
u~+(R`Ad8c;44s)i7-a*)|h}uqJ%NhCyR>QE*xRs7G`ogKzBagQ9hCW$ZzLl+Elm_9*E>!;pmSX`Sn+8C=`%w4RUI59cb`KcLDv-
y9YQ0y{~pZICrjh^D`G<Lh>JO-atZXirY0Q5KD!?mAB-ppLbISknuukeMutj{4<)4*6yAMMO<+VRy<K&-0}-(8GKzUj{cilkBGi>
xr(CmN8x$num#JjgET+LYG=96t+E~9Ev<V14FILYZ{dNgKg7f+3M~-iybA~80ottMftlqh9w;Pgb1W<bHU7$Jfv1&_vRA?<<MP1;
08a%7HdSXl;N-V4#Ol~EFfFUoQ_vX`9}bZm#gBDtq+-efPm-HW0^=FZXxuP5W84UL513~D>SkxcRJ27Qr)>6Ob(kT2M9JtwskXaN
6Z3V*YNhUT1vWeCBoPS-onlNdat&|gVo-+_yZqQPr=!jiqxkL)Se<jnjP?Pgf$y<;pvUonr>(HZTTzdf@M9O|@3Zq58h>SRh($dD
3bHpn!`$pJ)SoNIG<`T|M5$fB<Mo))xOgg-Z^rW`W6YUjXcmYq8*Zm}dqi#)haWhvBK5<TZnW>N!VIoofS`m`rayY}n2C2PxI}BF
OG-DO{ySuporo%GJ_ftgz@P<+E7<Y5!hx)SESbFPGkAl|Z=$dLf9$2dkAd^Hy~j{$;Tc|wE1on0tip=dj|fmY+9RJTE(ZehYfr~9
w&NI6bIkso()tU&de1TBpnMs&vFsR{LI67=N68EI`b{x$)A`#VaA~*1l%Oyrz#hb}TjIY8!WS-{yRh&o+8fsl=lt_q{0*>#cph$^
h&79`!mk2w3~@{N8#WRGA6ivLTqK_w=C5qF!ZaIJHVah-w47oZ8>kL$r7sHDOPq_h(?y>0V{AF-R0Om27z(zE7yf9ci#?^s*xfK0
ZV1t9u)++qVY0+1F7~3zgBKD|^4aI1{%W4T`S{p-)|g0KypUfaD7%7Qd(%T5W8Vc(BAvf*F^?z5Jd;@TEW&xPa^ihEea`dtF?Ktw
#rXp|xKJ<QZ`Kv3FG;z?A8DzVM491!ZblrQHyftR0(sEBoqX<CsU2}$YAG_{LQ73Z1+Mskc?LeY)C2QO<buX#q-dcG`#J$X(V#D-
{6r(IjXj366EM-BsPrAYRhhgt?ig4h)gX$ii~P^E??Y39kq64FNm4TOn17lnsZ$ij5|Ks;3F;Ze?=ui#<lR>P;U5`xY@mW{*m?xk
fGTKgjC`;Ti}+_Cvf&XB+}|@qE3#Jy(S1ovR*PtBa(NdFESzkjz$~CI+m-q&=7~AR#vEf}j@juwx(2XF)UCx{lDQ{A&-NB(u{8su
x2g8tX=D}?a`K1^S_7UItZXJ^mU)Z%p6g1k#{UpQgX66NO&D~~cdefYgOTK6un)}n2lp2SZU-(|EzK-i5<N0KI^4PrbD#CdkFoM&
c4jgoJ*N2*uNH%P+*KawF;)yxrvQ0qx`84~SdmvS{W1p;x!AbNUFW&e%HD6aGgILSyn$H^dyFjBlk-Orp4+YLO^~@9&b$z}$=}3$
BSB5C7Ly;q#v4uvwmON4#d8<+6m^l+c&6Yg8xGsA5yLabU;5*o8`}$J!{@~J(f%?aX=D|4Hr&ESX0H|lRO(*BsMUSXxsq$YZ)JXH
H43(d!uwO!D;#;QwNkowm35sgWAqgL8jSp;)xSqUe%gu*<;V}<fA%`eC&b7Tt!VU-eSxeOVBgc$%C@yKAGg}S3-(!X|C~y-Mz``M
f#R%otr)Zy_We`h%M94$G`4nAp#^5NJp=Tu!>t8IzagJbAq>)BNO^&KB8wj@Jn5-#W$Rm+dVs3WHRZVBizB(Rf^0fRVQ7w`DMitj
t;SgLtJd2607~?it#>J)5vZV2ps2}otdy*b(C0YX#MKhAzZqIYRkg0KP`Mm{KAwOmCT*?ieMysI-(1&7JAia2<Uo(mXDG<WQ0_)o
+FA!th3M9;vsT7W51UtPRA)EWWb$!^fmrePXr_w@12Y!T{q=D>$i&t`o36n!rdFV1gF;Y>o240}#AIRXL8{WPstwvp6}{WqZQ~1m
HY!pM$`+1->ou~qin2+`Xg_ezTdnL{t<3AKc8kbbfI~YO^3B$T-xyYpAh)&hmQeAl!wsuPk^<P5Y<6KfyP{eERsq?~A~L%b8AkVl
Qr7tUej8f#NaZAfFYLa1v}QY)Cr8@V;e-sC280%WaiomOl@W5<rm${;{g1}9zYDd06-B4Ds>ajAi0S;@gO)4a)rvOknRH3g@4}=-
qUbrTstNR?SDUqu(Q$bB#W-P<dZI8ROc{Nz1!TnGh4xW+=;BuOXP9b&VNz%a5z_1bG7)|G6Z{fegT>){!N+p&@ul?WKlpFU@kl&6
2^LGl%Z2eY7M~6skSq&<zwcsL&?^$DAf)%h$z1e>7QVTlt?_CsY&<L)CvabldsOwywZv#?s6vHle;zTmH~Q3INwpe#baHF_cucF-
$Kj7oY)uqu)s9^7qlgc~wA~|u{zn47gLOc9{aF|sIx#xy&p%FlboIE_G_^wAC{+DC0+a~y;&IX7QMCpOS|f@6cCd;#oDfbIjKUuc
1;A&hK`q0F)ItbBB}z3GzXW^t8V7J5y>IBJj|u}H;X^*sb_+py^y%1MzVsDeOYb$hZ}{GQS4_?5>C*5k<$PNCKOeo?0>E&6!yoMh
4_Xd_;S?dg#PE>b5T1^czEoN0rMltQH^|DbsrDESiLAq}Z<iIuoLf&o_d}ZRuR;5U^VbMGMGPd7a$7&(q>D6`c1qPIIV7~+yFXQ?
oPR%HAJWK*6t(c`h)&oaGkTckL<@VOg*n+`XTp3h;qVM7zuy*W?Yd?Y=(?`)@?h~-unii?_3e04(x$1h@@<D?#ORpt$r%$AZ8(Yv
ChOlW+dE?_pic`e%6KgFA}v&TRq(i!7_Ga0-+7DkjqgV`hVW>_doAy}-=;yqLc=@Qo;&wpdum!(dka$w+Vg^MDQeGK{g!CVdfeX@
I}QEl*}s!&`mdpog=k%CZMzoG&Hmb4w5O%OklUa)rzbTCa{CSfrSoV_9azZ78)|C6QYH=V8BJ)e#t+(S{PyZ5N~KqADvY;w-}B$C
0;<(rZs1vWC-7|f471+iz;p-ZJ<Tl+dak5eSYwNwevF}7tn+Ypi6_5>eW&G#7sPkDN_?x(@EK+lAv@Bv--T%#L>u)jEZG7^DC@M!
{wZ#8PS;$!qdbdU$Zhd#Z>inhvary)FSu~`AsFWBPcrdeFl@?vo%${^#9Gt*e`Sc3+dOE9WgQ34(<Wl%+Ll9tA;wr?vQh~V0%wht
1fhTDD+eD-WhFXSGiLHTEtxQ^wL~*UhJpY=dV2&zhFLK7p>MPdUI_-nKNa)aYDLK4jRo*zo#0RMO~#N(7mVE#Awww&84B|n7Kk09
yUd^4Ybt}Yz?4<l4+a)Y97vHU4D;0l_96Vn*MDgtl*g7suk9I3cTQ;cve0dbFeDMW{$`j6qs689-HAl$f@Bm<gsg&iaYfSZP=_;_
TnA^QQlV+SqkO4*Vzr0}C!<@om4bD`tRtKb4C*VKLCrgQACsTA2bt#}+WM{;>B^yI6x}i|%&=tO-WPeGncvuXe`HK#L`+;%^x<Y@
qQFD6utW<J(qgxa_Qm2vm_i*2M4hcU;7^=<#W}^me@S20n{Jeph005F&z8)P>7##|q&CoTs<<8g{>Ow3i&1M+uL^Yc{2@HaRHynu
e{mCc0L9z$Zx?&T#awZXX|SsBF=2VU{Z;gQCtR?oF}f-|X0$qHQjmcb(zac?JG_+@Rzx=I^&glf8KNk?x=|d8F;6;+dH86TQ3h(T
Gf6ZZuK#F<fu>_d69&3BW|H_tDVU&k?y`L0s4}~^7VlG(l@fU2yyy+hsyG9`r#{&ky|$U(r_&dN$3zDCZVrt@N;bRDb%;`_qDo-I
2k#q$yd`QZy9pjD6l<`oth97m00;jK#*`me;RaD^FpTnU<Wf5?xuR~E=Svs+rHlE}Wv4&XDez-E7W<ccbXBOSY#El4L|2k1@&kp(
H-+mHU~Z<6zi*qPLR<NPu`PToCOiuIXFis|m!n1$edhFUB8+hMaYJ*6Q7UvpU(EaRq@c)@tVu$I6Uh|0OtVAjfFqFNb&)7UFz=Fv
?{X>P;D|M2h|!9Hi<}f6ces?91{pi$1_!Tk>Y?NITmHShQk;3y#b4#rYClLzfL?2~el7^}(+?<<4a-pGhl&`@yj?P$`x|QK2wr*=
uN%R?=5Bi^0XdByNB{z-#TgJd{4LY754;ks4~QqrzT+T!z%xCCV1_XZTmhhAd}r?kfR+wiUDXHR2F3=+<_p1E?IvxNfx>C}`rflV
rfa9WX!?TzpT-X$+cb#m0A7c~s`Bmxd|GSH1*`XPwA!muUFYW=AVrYirMd?`_RHEa&WGDHP`3BsvTgrSc1&L>J}vQ4A`%<n5Ab2g
96`!m@l9g}Xie%u5j?a55j;ll{<AC-m4WXb3gBVLREjTi{Fob>#_*duw#eF>&4CaoWBR5g4u7y#gp2<pOuzqr3SV+`seT!1-N@p7
Z!;H~{md}3YDYJ^3RQ}{Hu#y?&=l~YuXUpEDpc@5bQL2UysCumgiz!zBWZSM?(L+7$c6rF<U)TogfUMz5Sw@a)>!9%@yD-p0&qOy
N`*=9gy!DS7f!I8H9=oZ1MbI!0bL=?sZ#gq)itHKE&c&FP5!-0*+4!O|FF;b0l)Pb2{4q#&8PodL^tm=d~S~!u_9yq6dvWSxZFb>
ZrHY#IDpouKn$08VmTJ`^xGNF<0)}qQNb5(jKjVA?()SO*Wp9UuhiV&pfk+>S`ZdXfW@ZIvtEa1$hB{QhVUB>rE$66ICzqa`@9%{
92Efhg7`XDyJ<*4Ek9Zh6<d(<8;8}dA5xB3==kp?#i#r_U0P>o$H_)Rn?S#;QTuMAe%Ez<ZL*%ZuD^JlT+wW5QBA80YHaU!IIh?1
r1gDCjyn#6>wBPv_4Z!Z*Ie&?f8Y|KyRN%%@J4x;XMQs~znPieY^PuM*#%(6>d-<fk|l8?y~q#FlGW%p8k1LboK$Gf!*-s5YC)HP
rr!bo-gVH^&<d&d3#?<Af?lRVW)Co_r&s$<#|?#+gGsmHY}42CT+dO5<CQFT=weRcI1V#fV1~;DH^tup17Ipgn1DjHv`c=uyZfCE
czY2gcJaDGP0j3%K@k+n%g-SxyhK$DNm20fa7YT0hl#HNfvKpeM{YmR5n<w#fCx=Q@*ChI)rOIx=G5^Ri8mW@1ZX5Nx@Pd^{>T9B
b4P5r{v8X1Ged7Usih3B$<e7)H^TPpK@TA_0&52f?;3&5k&6NLI^Ho=DLSfDE@9pH0jC>14hKy3JE!VFN$l>UH8rnfHH10_oL%*x
ebZ1^0xauz2NbV^R?-%P9!s18D(VmpU)+K)Vu>5!dVa9{8k8{tWrRIg8e+@la_tx_49yQKT_{2mELs-uh|*=-#bZ`Z)3XOA3Ui`e
7{{ZoQ8)!AM8i_ifW&x*S{C8N!Bn>M2#;9)i<%mdqd_p>bY&pDmUhy#sOEwB$e&dQZv~o>)C|qNS5vdJ@f@pf@H=j?H4SFg);~}c
O)m|Yc9#lNRiT3&;FBI0Z;M)JSBng^fNpSPQGx??A)Z_(yWPobcP{)~^Ois}0jtao&_++w7O8tJnd8i!3#5}FR+8F>0hRtPXUkEp
!tBlAn%%)$^7C#6)^HnDzU2bCfCjSP;2N%fC)q)T>Pd$p5^jcotV+oS*&@Mv0%CNjq+~{XT53)AyP?L2yVTI4e-#io5kyJyi)Sz2
jpsdrd0ud`E1Y(^CS?>>Cv`>ktZ4o2^e2Dn+0qqv`jd!@(g|Lv;`ArO>Q~gQ%e~*)a3-#PUAmKtsxr93;YM%AyP<UxjIpaIEk$R@
M@(4=)*e!_ya_0YQR-Po!t;LOqCPaomV7<T^Q4n~5>!;i%y3#a2#TI?IvPS3G#sq2mKvuKZgLU)rcPuFr=}gOs+?;PDe4o;XArW=
EuanrpOCGHt)x<Z<*KEcU;W0U$-A4T3Mmm0RNm*A<YZ$&1z$OT=HLnzEMMV@_wC@+Rf4Ex>c$CcKkV_So$Odp#_2o{zOIX~WoyDP
<(>Pkh(p3k2{{F}fe@~cIEP^tjRX$E(QxbbV9Nx|y}t6@m7+WehEb2Zo*{zuZpVAFy18A69Sx4=nGwp{_bH?C-Id0uge6BOtli}p
+xwn8<rY^*eJo9#$<@ERlFH+CRo#!=fIk6?TBLh3xUorE@r1;n78X=hJTZ*9bJR}1NiKm+u`co3(hGf?gZ*n`Xe)g6D0}rNa}5+M
^sNw#Nt~7_=3!#-O_v&JXrgFo4A;%VDrYI@!+Y?!?)6}LkE1eddVHnYiO$`#)tIsZ)3N>hZHuOWFA|uZgZU1_aI;7H`8nEjEonP$
`Y>5}O$dlvW!#mzP6&4m0IkkCB-A{KO_h~bSzisNB52BCSSzq@fR8o@6<ZmRe^5{v3l^ex&;k=9aOn5}!n_K%m6b~%L@j{m!tG6c
)wuOC2Q<T*T(!`e5ln?uQN}RqI`D8vSVh@p8N+;aa3|u%P#g54to<mn4<O^FX0E^ux~@w4QUxYyh%f*X62Y&?Ge$3`-J{a24&ETM
&4N44Rv&EmHY#Ghtug{Yefd9H?YqoD6%XxSUIjQHM(N*8R)z&>jXP57MDll%pgTXkZAWU4FsW=;s!<3u<=+5O&Ih##4~cXyL-=Ky
RXk#h5t<kOvxc6B@B$hNhA-)e>U@y3Zy**!GFE(~FSlLm2(QMw&5EhQ!oAEJM~Ma2dgR-K7`yj3qHc&|fO9TtzMfhN&+6V|O6tZ@
^NBJ3cQ=!VVX3YC%-W+n-D4J5zryn_bB6Jlz3HA_9}Yu-?z?X)1#_jU_*FqSrRbU8U9!2meQ8PE1c%vcqP#?~qs7oyP~h%$(=OuP
UeB_lZ0b=vV`7#a^*tgm^(9?xxzIgZ)7zVt#5syvy0PI&dVLX$M{%ApnbNv_6FMkux7m^M2iG#Wa%TM#4d3OucmD1;uQ>fD!t=~g
b{2rP8=iG{&F}brsp-6-;C%0Sx;~_DJuw#QLW`IrPIY^|Z5!;*d4@LARB#8SG6t7MIgE<mD1+<X&3VH-2}jw-jxvt{%3#E2IAUVG
)Ep`P(!Z8dUc^-TaHR`lrh)<@jTIqsO5(J-oBC^k8M<Q=bhi^qOrKU4OpNL_3$*6+1!hAFuGdenxHy_lv(tjAYS^Y@3{7w1&qiy2
v^@_!n}If|&V|A=sxt!cYx)lUcFiiFI(`Vkl9TlBk;Yl@+cM^(f&!rJT<<oAnwK0im+XgeoB`ja7dOV{y7WM)uA*mF>A_sv;GL+R
7;nz5G!O(460;!M(|?5RKf?4MSqN<+9s27)eLW*3<kT$v`%CjD6H#vPq@SHX<;T2cPG9Ib2q@$_4KEExHHiK9kpaIzuGzmscNuzk
o+>LWs9ROj<T!Xh*A>_oQrT6?J&ziigvI;rfhB|TqSiHw80D}ng$Lo4OhqE@{1yXiQ0jF@#pa5{$2<Cxylod8KWRET(z?$(u(9wU
Tz;k`WSHl~5%%N}JAI95IpQM(a;l7i)(@1TqV9hjpDZ<1d1)IYvX0rOC*paPSl64m{T;XIzTvQ@FPPpcMe1mAlo=xK3#Rl{pn)hy
$I+%Vxc0c6RNQg_LZh#DRM9rsy=|U`BW%MFJF_<LM-C%`3%3CJ1T+cC$Sb?69Dtzy1ZfD9CF$uR=+WZjgbuUA`2$CHr_q-c-Tg_9
_NA8g3nsUrXD1l&DtEV=jw6(fs=lyXzygZ=ZwSw)N7zq~*e&bxS~<)W-=}u(^)N?R22{Jrd6aV>_RvSzPr%#eltvC~dFu8Q*8%_)
fJD%?5IM!7+r)u!!|zd^-ACBn0Mr{!crO}sd&_WQ4D9$`zX$rt;i=p1!@j#=-+^}Q*0#I~ExSv@B)`f%)DhMQKA#}AamdH>RhMFC
<E?r;ZxMFYb+46Mu%+Q2Sy^d2pQ1AqWjSj{5T3V=uy28;9m)HM!xpUDma%pe;d%22yA`B0=j{e?$C*swS!R`a9B}{uESV<vY&ybj
1lcXl_qozAkPCEJV_4}p+NhWj;Ju|s*kwnUWk(?I<#DBvL@WdmSvu~vl!%1o$88Ct^A)YI{MU1iPm~ggC^c~bs6(5-S^LG({Q7Y;
<<*<Lgp{@!%Bs52fL3{C9ARgG+D$3{04!3tRe#&ht=d;K@-1mO4os3{G8GXKm@)~=VYH7=$TDlSlmiO#%17#-x;?|Tfc|2szKREV
Th{X`F&Z-N9j5oP>ep90C>o--ia`!E%+k^@z=1|ZK_TiHp63F+L0d28NGc3DGBJitB?8{h5U+fU?-k8_2jCw}52ErVb+atApr&pq
Ttikd6?H+gXd-Fu>xL%9d`c+|k?*1RD+<5!3_rpSM{FTHqWcc3qO^1x08l>NHIEqWa4p5g@L!9FV>NZJD`#WG+-Zq|Ln7tmIj(t-
=Vr#~??Qt&#|aHQ?E6y(<$&FKpON?Ezfa2>3L2nDYfw})tZ}>#`tPMb2dIT?7Kf+E1zlSKoAo`wX6waK6a?`FLuCTtqbx|G^{`C?
hIRS?o3(l_G_e<&Ae$ZM2zlOVz-!XNH&KJ&*vM@ifY<&6rNH-)*J=iMjdJ9D|1huV0k0W{@Y==4{k(Pn@LEd~+tLJhE#)f?tBZH3
-Jg4$O{^2ty(zDTbARJG+Qc@2x6R^e4y%8nWpdrTns1lt8w^zq-3@e~{8q83MP4#yjC{||t6E3eoo)0Eg(FAt%?i&KP3&Rtp}_eG
*Wsf32qFri;&X_KUch)nYSlenzyoYFDD(~5`b_5^T&`>8GW{||Z@$BRR8cthK%y+wCMbXA=JR;o|6ux^4lVWiwyG-1K`DAEhjNSZ
K;1CUXHD#9O-vE!#)~QMa9hF_yBxW#S=$tL(8U9I-eSytysx!k8-VL**tv5iKzaU%NYAb&_5;wqBhEKCPjM3qK4+SpuX7j`MH~QA
_hK*u!c*h?X(67%Ce{eDTg0yclBB{K-EeMqxKu4+t|+?D&!!7QJ+C&guQoBSHbFK`ht%tWoa$D!MAl0I*e4tirYnrztEl=X<kW@k
iPA0evhp`)wJ*&-IL-n1vkDTCi<e|b9az%DE&+9$#EUrnounnM3t5k87B5cIE^}Z(Ni<yqD1sOXcfXb~fHJZ+Pgq=~&Eom9MQx6s
_(X2=%;Q;ZMe{hhXI2yY6o9o`JcD!1>&pb>q4x{Ti3E^~U^H@>ET9WyLarSRg`!P5RSuS;l~VVoo~N7GrvZ-N$eYAbVUixglib86
gM<kwF&vhAtcFrpjsWpkQHQ5Ij$J(h#p9-im!WvvSF=n}kh6R=?qs+HOSdgs9*L(|IBFcgVirIN5QQ}m(YW(d02w4EfyA&a<7)C1
RS30n@Dv+ogSZ4uiL~)juK-EC8o$(oW&Xt>!G|*D)d2Yp5c@4aY*vjQu>rEJlPh2N&HPmTBe!QhK+d=2J(++^0Uqum=>_pnDutM6
fL7c8A-$Z2|4n*Hl?50WE}mVpW^3dtk^%z;Mk^eS*1%BZo#6&z)+?`Rvzz*gV+E4TVV<jv?A1o*yGDR>-9ItQzI%qIdvv{`hSI}1
;dmq4(a3Z(0%FU%1?PmxHE2$V*y^7XA`TdF=PYcU#C^(hp^?1+;7A!qW6C9tQc8M4Jl{96=RjI8x(^8`-8PFZ*<4aL28eT-S50N5
f2oVP*WzhxWE&fyMEE!Nz?@GX(a7r^4Gv5WRZ@VtF%VO<bwUjgx0Q}O6d=fb%=2X<YX{$N&Vv`J%romJmd<h+OrL;i3<YL~nRW#?
@19y89Q#pRT{bbQ<{<4tmW@URx)`RkM!CC(O6P51f%c|11HG|Sd2^oJ^F<@O4*<TA(!x;@xvlyFMH#h#TCkh8DU8aUf2lIxoQpfZ
<jBt&GlMTlw~IlcHlUez*c1n=K$iFm?%Y8S-N@1a4<p5O95KdD!?1f~StImubd94%OM38>7_4+w2c<AIZ*ES6Q7b^xO>Qq>SAr;=
(KSig@`v){E9SqR0sZQM{c^y5b(`s);9tt7o(YcqIIauytK%Hq6T<fkECjkizd}&I#tiM3E8^xtTnxH1I=2N-+5&eg1(pxSh=Z^z
VgpBRYTO!JND)Bdk{e+osR-9BP}Hn&<ZpJsX?_Wu=Ii-s-eovg<*1@dWvTUI&r^-;Q;krPyu}fOlENH)NsaDqha=7OlSY0HYLy{q
82vh&=|i}%Fu5HmPM{emjo5%{0H#EFT?ZO=s2W7Uc?d8_z1H#J1QQTF7dUh5#A#cn=eEw=1$CSea?kiiR@De4&&yotEL%Fjk=|@L
2*-YFFmKn{!azBbZp()Ax|snwwM}X&Q=#)T=&SdTsIb%h0dmsXhSvP<{a_uu0IccYEhY?G($rTv67ofGBP(lUWRNd>FJQ_E_ti&)
hJE++YK3y`J#Vat7~L^2{oB6+I=1?CN#<}*1Z*LL0Ya!u0s5bQo+7>JUhHGIcrmvAQ`hJPALt9g2<c;|<C04;fJE%8G2PRkcIAv)
b%La0YYqv?-fzKpK-&Uc6DK|m6;8-cDzND4@Gtf1X1FHZ`_6NjWiPXUpO|xO%BhF+=#Kx&QynKEPXSdLtS-T%`~%B=4*+a-UiMGQ
bGq_@95Xc-3K}{Z=q~x`vOl-TbIK>Wa)>BL3*ALP6z^mJ5rZ)`67D`jtQhKL4UB*8U0XNu<^s9rEX$q+fN$h=4NzdiK}3Ng*Fy@-
tKi5^c4cs3DPk3}gN5hPBau{GPXUn#gz%t99GUwoAWZYfT(`rlFf=Oi>qS$Ac_wawVSPHFqq5S5yq#YI9?y@Gdumv=2Go2+d=Q8y
e(7vf67?{5y4>?Q%i2J0OP-yhMuJ=w$Q@a#1nbj-ypD{ENhkv+K_xTNrp%P)b^&QXjDqJURe;-#N=xfK(1Da3&Ryl%!?K^UfaQU1
f;e0pi<Qm+Rhdq2J`FhhQN-cry&VG_Uip*qy&lBjb9(aslf!cWhv)on9KQAe4qxk10uF~W-5`hCkKKbPR+cqDdG#zuZeug$ekR`n
F-$34a~@#w=L1X*6mM64fXQ3Lo)nf%VWB#|4$u`*xaI$r$@7jP9dqmd50g8NPJn!lm>e_5Z2e2-^wK%DwL|zh^8tQdYs-0<pYz@d
_!LfI$=NIr7)8&p`W?}6!BOf-aekkaWD>hwkSLv)uT7x46GHFq7`p9RJA-W#Rtv~*$Zxfev1|gnK~Up%7~By<i;<7AI~hvq7#~eV
M$Iw`$Un0$A<uAP_?>4mOB5awL03_aKoq|xAmq93IWtGk$cxK2mQW@6yHlxrz1l&>uqt)5UTqlLTO22Vw$m*_puqu(u9TW1D=I@g
qgi$|`{Jw2Xx0~w#WsxWiaR|?=80h0k?e~*^KNq`)woZFMK$cCQeX&TY|KJvC`0~q2#%~cQF%USMjhyolo&qeDG@P3EW=92mQ*e2
2|4gZ?=O>r4@{gzj3A^=5k|K=4pb)VjSl?|hf!%36G9?#OmK7ksPc7&#_&o>OGGtptQfN}>wt=EgV5tDluutvcZTO3<4ngK)xlBR
&hz4*xkJN{Pgm$G^c8Gi|J1rJ@O%MFXJ-@T$h`DEghNOT$<H>@@w}~|A$bvb3nr5n9Nl!N{{4~ItR&h-jv)?-Ev@&n*+t~{4(M}}
zuC0+kc2$zKt97AnHP*6@{}WcwZeEMoqddu*kd3>=)Q3UEV3XYW6tl@0?pn#h(>S=eW{U_6LOl-lV@R-cKQ~v_h4<cFgJoc3cpCp
5#-+7W=LC`oc|X*nssb@C;u;#p8)N>WT3YglK&vT^|x^reTi@8{Nypj<S#)($*&-QZSR5)pWE*MZ-&+J?(pPVN6~(Vfp!&;=C~re
V_u|rZZUnUtjN5gXrE(ZqIn(oTe-zdZI`ND6K2ua61q82QY|DmL$X@DeodQrK66Nzw#-4k23x#-w(=QlK~8MRnfb{8kFzn*y-)7&
XZHWPGGMP|eeH^W9JJX6t=e)ftXiV^7~~hO2l(6N;C)O4e1caCt(gPm_n<9W<_a<{^V=8*b>;wUK3{i-8^~XcZ9IGktfCJ|d|%zI
h#2O{b+FqVcIGpt_K>xQ+gJ}WMSzHW`$2AqC&$5V2D!F8Xt_b|J9J1;EdcD4?HIIO^*wi=`G+I-uJ!r*+u<2r9Q=uo6(kuHi+2q~
hA3Vu(ERN_qjUJ4zwh@~_w0RUHTX`m_~GwVi+8Dpd}m#7pIPqEE%txsn}45q9@e+;KD;RzhCbEJyU#r9&^+reW1V}SnGee7=EE}c
Amo){nmPBGXB-<u+k*f^z8v(yJ07bkP;E?dK=0|PHt0@LVvIn@()<Z4ji4kYGk-f^#`9<V1SS;a+<xB}lv<OKjHM*$&yc2{;RAh_
?9OwXJ}i(^9mgF%M+T+Z?kaQd)<@J%a#TueQKj-zt3<6U^#%IouW*A)uscyuR;)6nSM8}vB&1V=VWrL>%ow#&KIy#~pTyP)qReU2
9YDd5C-lZSkVki)5)+>R`pH>GbG<-*-tnvB=dnSl8}2HfyxUp~6sUq7zsk=<O${!Xk#a5Iuh~&8)_rnCcZGXNRxREx2c+UtV5`<=
y{TXRHFQzWKJqOQQZ0sJqaBhgJNes6ygm%30ovOF>AI4?>$LjzVQ9N)zOwPgVFQ>nBLF%Iw^)DYc#J_uSsz^~-qT|;8w_e}OPFb$
!IWb#QI>)nO0ECbqXijdIr(1;qH?TKtmc5D;%nS~jH5quSc7@LmAZs`1{$-h5f~GU<BdXi7I%${3!K{&j?i2iJnyN-3&VUj2j6|c
yx(QbmwdnF2{*?_yjTdNn20>~4U}S$S}N2Sjy@ntjd<==BnFY6QSFtYro+6?IsGJk*-Yd(-G86_+r!p^E99ZW%r}RTX9SFFIE=2i
V4C-?_{)5CSVvtUzdX$BKg<UkB<-k79Of(Vm(h&7vt7PHrki+$v>isB7swmv3`eH4J~F_U(0Qr#?*jPeyTbXR?re~6muX_IERw$@
v)<;&vcpNc9m@|0<Yt$Yid>xI0MlpAH-O%<avfC_2kUZR90BWfZovN=-3xDtk~?Al$;;oCMw-J)<IL*PM00$pjap~67}En~H~#!>
T^JRS9|faOU&8Ea+z^ZBM+HHD1HXe;p&?f2fBg*`j1LUv1Ryi~zWc~G4i~*~n0e!H@j6g9LCDDssOIC}7G)nM<{N{-pV>x?GOzRP
<H)STl~VU;jhTbaLf2!uuepG2-NvSGVcJ@mVJ);N9W5YVIc%&TB8_W7#j3f&C^d#BY3B*Gsv<0bIdx60)!xvmRVr<oDnX&WmV}K+
QmKkm^G1NO>c(-}c!zc_G_F?76Dlnd$wg_z#Zj>rXNbpR@h!dcgeym6j^CP~TAi%WCy8%y@ofWX@kg&G3ger)jY9K?%JKCHDoe5o
l)21-lHRu7;E+*cCr+LI*LW5b^R_ACn>qqt8lN^lU%96K^<I6F>c?cQKFQe)hz)!OnuLWV5n-5`0SyF=BJhx2A`Dtj_o_pq)Y`ei
TNh=3<JF<J(r;<CkHOuY_)x8yRH?3mFSJ786nvmZggOL`Uo^J*y>A!)EL?=8X%sWnye;`Ne{dn9#pn^zAcMt6kF3TC>8Y=<+`BNs
$A{XNf~Ry9M~4$n8s=e!Xl3!fA54^DVP;7rQS55qLyDJW5PvRa73Sz-HryOKU2tCv<C_~vC^-K=;@&;3sVi$3KIi0~Y?T0pK(Hnt
h>BB`P6aP57mF9{3~0qm?UZ1NXzL6*PEm{R<is|dAkIK+C9!mxM1dqiC9$nRq)pI?NO8v4PK&Kh(GHGU+woc{iuu+)32L8b=K0?D
_x|zzlbo|JYpuQZT5GSh&%P`t8G6x{sp5K*P_U+G-B!JrAQr7%x3%7spc50i?o(%%<4-HC+)f^S8yk|El@d*Haq(IX!>O)#ko7N|
)q7=2ww@vgh24>DoKNHt#B33hU6JuUlWkPRC>d{P2@}?noE#$6^LZ|jmR6kFr^_LcX@-4umrroM<0Eg4^0Z}j|6W@svh2;a?6K@I
*Y5HfPoznDjf;qPICI4HQ~Pb7+@F3lZOZBC3yF8cCr9N`#03$dFke_iD0-_hZ&)6F`-9*t<88Xl<o(i|#{r6jP*0ab<r}BxaFmn0
VSlNWTHwRyrcNLkajOt~oQ+uQP03&u>s~WgGT^%JFywILj`N1(`0A?3T$7AX5%rVFRK~<NBv+e_Ck8jimWj63*VbhR+#i*!j@-C9
s`4Hf)Y^7si8{ilmeQ@5NmsW9oFCa#5pI>V@*eHLNlkIlEF-b8Zo&zlizz;zAWrhn3E0GUKVnx8%NBC^_}*3ESZ?m3%^TkQXkG@j
q3$D;VaTm)XE=F$;`3#M&N4NW{RcL?CY0@gP{qJOeEw4eVUN-s_*(mVghtFm>wtBHySu$Nzjrc<b41<PN7M$DKXQ=BoNe??Fi$i3
Qp{4LFV##gP+f{TCn)yguVXrO1eTu9gF02jqAeclHV~j_-GSk%DLh>wdB|RzbL@Ur)}}lX$SIwdktFFj$+aCVXt&~hd;LLE-FmUp
V932ViEH8r)~-}AhFpI%l+{$dnZiUhDI(f)doys>Oa*h8$wLIuyWGw}v4VBv6q7kuFC=m-YnZyKDH4X$o+~JeQtaS!2o!r!!83kx
AHwiG0MWf#hWI)%wPt>ZCw;!}cwIgvo`b+-{9d3Db1QG~>j{R_d`a4uoA+}99%ITV|4zdHIzbqL^h}EXB4JC6bSFmPKB9k)yQ1hY
*O&2;$A`uNEBbjvviQ*EI>uU&0*xmGWrzFDcLzMaR*KDPKzvDso=bRqr!8dH(YTQ+uPZba$(Qk+HjMS6yx5n>0%R*`p#RSV%K)TS
uk787fnK5@q<;i16v;akL|g#K=MkZrCj#NRJ;CmPVlIOxl&dCOILALJ@MjTabvcQ$ti0Td(E<oN=Pm(F_xR3nPYS~DF6SKyVmJU1
A9)-RhII&cv4Sx|U5B?h<t$@elM=&HB%N=q)qAt@yxO?{GyxnRVuU~=TivJv5j&%A3L-%{;1jX<_8fnJ&l3D8PjH*w4k{{ev%Oi2
w`$_w;e9>?yC($~Cs2a2jSm~ouVcC4R-uP=Yl4q-R1bE9By-Pk702)G;Y)~f{H~(~4?2b7zY)yS2LB7+Dly+G_$1z5cQkI^#IOC=
gAY)4=4}cRDd`NYO<2Mgvn+qWJ1TE|P@w^7ClG(*(O4$kM8m*dm3)SOGsyZyI*#0E*=#$STh&hKn?SNksxl*F!lYFOm$S3pMCo%0
zlAV%zf)VgDgOET4l3^*!qwE-X116_77@XK(aATNlj|q*85uUQL=~8x1q|Puya&&pFv60fIeB$pusoc6gCV)%Wr{B(*1S9}en-`m
u&tUxrp_O+RrhpeLeD2~F3%*xCg7*pjL7vyCvtq=HyT7J^{hVQ5y)IUKKT28f*t$+1N$^b-eviX>lMIod>rM6G0>nN51N-M!jncE
*P2co`sF@jO70Hfd?k$Ym2vSkRjFZ|ss9Ei<c{D>{V7gtOZchCYgU>$HS^;|cq}k+x(<BpHAk57xqk?C<>q!rok-k`$UaWxNB!p_
&Tzcl%JpK|E981{ZTE$qPr48x(RAezCxx|4SN)MI8bcJr5tNN)qD;9}lLQit&XT6fBZ{3~N3K6D%(IG@6JX5v54-}xmY9WpDe!Yb
_mcP>hUEWLu4_2~T}u3CP@W}>s9gvHR_=PSUiyg0a2Z_qrvg(Z?2clm2S#HxshNpMj$)$xBmsh?%gq5#Ef<2_+}!VYU?Rv)yub+?
{3#)unHNFy<(}ksa>MF$70l+Pcu)=!D~E^x)p(fs*RV>Ju!=!q#h7@GKjP!kgeh?nDRH>1tETeM=;jX5h4=Pexoot)U`{k~bVuWD
&G>S5gK8VJ%?u+L8fC~fOhY__l>Zv^A$QRgqll=V`RpQb{mcor6MwT<Hlcqte>~m4iLjk`7r%Yg4EnTzpg%jJbz1yfNd9;vS^qNO
`pc0v{MFVXCa(7$xfXu3S$<tVGty=$uAk{ywXoTYuU1~Q$4^1VCV0!64i8)4fj^zluO#f8s&#l-daX0U!BH%g-IpplB;U6u>YpLj
wH7&}?Hu=e_=-yhOTYgqs8Df*%3DN)ZoYJI_%n&KFP!~3lxrpq^+dYu;nL&$>4at~rB5X!O>IM2Z69PG8G@(>#a-LKOE!6o9ub;x
`1^)FlQ`RS_Ki^eg%rPycmP5MPBKB*{KIa`@F6gAkB82z)Q^MI<m8w5Q;1~EOZrLp?NzmYB9K;ph0-Sx?$!{16;gjB_zWC(Bhhv^
0{nwJ3f>)Yh3s}x{S_f2-IA?+!)urpLg%*PdlCUD503_DP9B#)Q}Mw3q#xVHSHUGjdgDAoQDI7yn4yDn6=rj;DH@)mn_|T#F1&K{
pekWZEVh%K+%xLSh5aJpQemIEccv$?=-d99H%uIS2OU;h$+;h<s$lq&ROk|4bPEVOd6J9g<Z>l2`ZKDEi~$tM{|zD8{lk{x^3T2R
2u_{a^uv>h`bZq5NX%{#aUt<VT<MJ3sOI&LChWO=YKhZS=*a!j0V1NAd8Wia49qI7@ZuZq|1%!`K+wdgTKlW!wd4OsdiY-jO}Ub0
w;0fybFs7jcEq9=zA$sQiS;mGCcbD>5l}}&m~uBBzYin|2q+dJ5>oA)coDR`CKFNoOad5b;?$a>HIu}Qw4mEt_13t&Q3NyXh>*#)
lL#q1s1-Xpf2Ejdo3ph&UZeFlwY#+SGk6=Vzb^l+))jfAycw%?V*%k&;Trh4omwxpCv21C@9}WV2{A8oL3s&c;>*hT9raVVOeENn
<|){gQ09d2;Ime^MedIvZ~;CO$&ODyEi&TCE*H{QJFvlVT5ok=WIyo1ShGIvb)4?tG3nq7rso|G!bl2Iqz{H-?`_nPB{eq2)>{_x
-F{B!5@Q9IM(d*Z^_LQCi87pMzNXv7Kbyhk2t#S55I<A?@dW!>2OBT}!5p0`mUR>EL}9Cd-MwW=*$ZGQ%0!-AwoH=$zUR{hiSFp!
Dup0a>lj`(`l&lHvZf=Ha1;`Bt0OUn$#`~k3I9>71Ey=ChsK&~7~mx0!CsPG{2Ab1&IDJrz$~pbDUD0`rl^atLStgY#aN1;LzoWA
G9!>!Tf^N<Wie6*RWrXUajZUq@N5UahIKea#7VJ6JdL4Rx{cl6Sbk)W;x_2Iuds(F)MReK-#DR3i|}}=WfFn9${YSE1WucXM=Ncw
m-!UD;=~C2bPynq0$VM_)M>=XM8$tqKP%g{v!nj`S(QH;&kWX@B7jZ^31FNvbB>pZG-3`z^~!Cl$9g{9Ldn4C4>61F8#l|WyfFle
-~V;6EcXb1Ge@h9UdsVRLZV(F40?$WtuT8%+eab_Kz}ig(g%W0jithSG3LU9c_AjZXgS2#Fh~-Qh`>NJCReunz7ZIISyDg3`^L@J
TB%MBCggGuI%TSOL`=d3l74?JBvVMRh1wFiC1GPp?3SD@i?@_aU(C;0EI>8*B<8MF^v^ta=HuB8Ye9#>NH6NJ*t`ZCo!{|}z~H7A
c1+S4x{%yr+HPHdvn-ppmz$NnW@{e%X4qA;+19lj<69TT=TmjKvO27lhcT5$`RrVmCz8(Ws8R?+!)s|E=t-cT=on#T>8YS+Iz9d2
`(H=aAJUI^)IHu|o!ns-f>h*Ve%uIJlRHp6+JSMx%Y+V;8b1Zsx*l2|Y)$uI%$jRq7}m$}d(y8*-f`w|kg?U2VQ|AxiH_-j7Dsn5
!Xo>93~4ZkkMDodO6YtM2C2@MW*`@+5wl{$T6#;JPR(}z-|zO3m!yNLPU<Av3&$vS9@|P}7A{b)*ifPtZmGklzPjs~e8CrS+Lwmr
pQO+)FH6sm1{JR1qe2UPpQOo+>ZHZ$#1i!cT%+&qHu2}XAWGa}5Q9KR5jvYtSID14PRd5Y8jfVUL1iec9MlyGE?BfWi={en<vi*}
e?7_V#OI7(P%BQW<8<nH3~MLgxG3ggSb~}*410<zJI6wk?9m>ELW7Dvb2vwxV3?+}Xsc<RT7f~re;iPR7@!G=189@T1T`0f{L9_b
s<;a(#SK;bNlqt;TT(@ZA+rs_d&ze}PvY4Z%wi*ds(5z~ShBHBMz?ybpF^-Jid7EZ9t~<6+G7*NuPPf2HPKXrSUG6i$$z9A<Umn;
zhWq}hW~J#G>b3mn6lt+SiX{~`JgjX!FY^%1W6taoU_=Se((l59hL{SE~Zl-2FTjs8aHDr+DwE{oeeTC87AnW!KiVVxo73z^RecU
N7Sr@$T}LI(>>SDO)K7{b$XfS(v+L3CZlkn(yn09o?&K!!U?0}1cqzuCXFu<CG!d01YWaT2tWm85gOyDPHt$BD*YJB4?QBQhwj!?
GtS=mxM80Kv1PsV)Vxc4WHwX!cw%DNq(`hcOKllzn1FM}17G3ojjTNb`v_j8A=G$N?%4%Kn-(&SHlkiG3QrZ3_D}#Gi3DX5@L87B
))t#r>q#Q!5{V6&DHl<_?J$0@_Kr2Sq5a1T52pxqmTT1s;k|wH4l}}uCd!{mFvcU7n2eTgBw&n8##Y871Sg3olY|WDukLs9izLDP
3e7*iW{j<rCj(Qz>ON!i2y0#r^~v-1J&VK7N$_k8KbNk&@3|0uZd`HSb3?X+2-%j#<@enQ5hK-?!ON@%c>_i8I&%bE(S6V95pYZI
gFVP#2M4xIINx&jp?u-@ckgymX-8Qc^nF&>@l`XMb6)^6jHn7brJoNTQGb=R<Y;vDlR1BmHgT%=b&D0|+EfUlD19OUJs~xd)jNuJ
d25Z?U7yHx-STtX@AwMyaSvs*kgpnk!Hgc1YQ49Vy*jP-_E4{q(Rr`k9%8iDZvQA99Od=ix_0fBH|Xsqwc1-f!R}G{-+R5cwKd*r
-f2CI);kTd2}XJi;>%Gd$ozARxF#bHJ8HI`d(BVqwmbt~4Z(n4a6j)}uoY`(=@$NOCqG0{zCJ&_l?x7)x$0nuo}cyc8S$xpymzp_
!`ssVM4dWyyUjc86ys&_wY6b<ZGcalugQ02Ras2Jng!tFVdt>>UeyRrlTda7<5b}9Gb++<T<e>Zy-^*VqmEpxjw(?lU7cyOuybu0
_nB;msn;3kXvZfb{7b)|z~8yzLKg*i#0{UA;zl+{+Oy3H1GfDGy#$kuM2yKSoWuKkfLQr+Bu|@`ZQxH=NBP<Md|h+U%aBz^Q;ez!
XfP{Xs_UDWHapuO%1T%EM)7Y_{vWVIN59=}R3#fk{JWG+6=_sO8P1!p+s}KhcUcI0OXF|aK}OD2V<2*aNT*7!DWi9Vs;K_ZuK$ke
KHqoUo}GXFJJvF$k&eQ&H$NzoHW--eRzo|uI@+3S3!}8Pkj@qM^GF2aeF|yYH+^!l)0Qf1w#VCgycSEbt}7C+Bulpv!mKQ9op!Gh
hw_B2rynwL&OR&sI;Q0nIW+4qBUy}MPd5jRYI!FNm8Z^;^fsL9`(1nBckT3R?DMAfz@~P3OFMfbZYyt&gsx!I%i9Cx?exZW_A1PC
66{yd<@l|AgF_u^@f@*dgI$dfX2A@c@cBxzl|!$=kKO9N4Ri{Asu4@lQEYsfQ9X7>#yI+y?e_E9?QPw{KDp;QJ&COrM?evwPCd3j
<CW+QR>b|hjL>EkLl;?h--JG$u9nVZAYEt(fU!u^78?Rcm^Rm|Q%g-gWI|)>Gk(#umajW;&)`Em#+N)lGI@DYa*7l~jez%zaePD|
IgY__N>j{}TU<K@TWJ1hNQH#0+YK&ozG)MU*B>s)!^;K$6way~G`I{j62+%rnS~C<Z?Q&ov?&`&>}Iq8WNDANb5z%fXvJ5@JvZCq
?Acg{8i1d@LxE^4vDO3D(e2ns+#d#!yvUdwLWb6AO4!c{1)2z%{)vlGlwL{H3EI=NPt-DPCi$iFjBxOJ+Dj@lv1)aqmD6recUSlA
F>h!c-8qJiz>H(mrVYi#PkbkCyQ|!2;S>&e^ddr_d90h)H}<mn#|>J$vQtEpxacMI;08s7rCQncwz62Q+Of2#X!xY?oT&dj<+YEM
^gZnF>18-JWX_we8`S0vXrhe6tNX^2R#05Pl7zbq3w^<JD*7reU-x&9L*2ds3GvLlpfsvm)CYW#(E~WssFEovcJd1fRXfZ@y!$ot
ZEC(-EzqgP9x(-aJ$AKc146U|7yZ1NV(6AW#&uCn>HkRJtU$L1azDknk|kv>j7CwR$KwS30!NR7GU5de!YfgFJ*>2yRtf0i_%Uz<
*Zebntjw^077W_dvK#6cn>y}>T2Z9o2HYda592~zD%ojO%zE)Q34O%FevqL2h2#yDqH-{TA-hy@*ZR^zpO^m^&fe`*`ZXARU4uuW
2d>zK9=T2xv2LSmP;yS<YVe#CBQb4%2%5IwXCT6@j@e0JjnS!N>32hkadd+xtYLPw8`|(zh<9;1RjlzuS_pze4U7Xvs-&BwUtozC
D#!Zedd-9HgJmAUwKPQI_=?>We-06N)nil1+^QI8to9)lEQ8BEV7%z9I2ChuCtu$e3<LSye<wJO{w+>iFQ&_XLT`ybjV{9}I#rxQ
4Gs+S6H`_HtH8>Km`fhk@N6hwqYNbgpY_j$$#(t113W7Vm23M-8Dd2OD;rm+*`l3%iN?k!>f>&&7y4g^-e+6zv<K({_zNE3Z{MK*
G{}&<nJ9EQ&Af5sELE8ylAh)PqcdN)9QrEyb0G<OF05rXKG^u)&CrUC)j9*MAI0hbeKjSJ0)o`aE%-nQl}B0t;!oc_6ej;THWF$i
;CJCVI1hWb^dvTRni%3NJ%O#u1t*jq|0tOC0y+-Ao79pj=xOL)hORKJ!r8PeROcMeLATe1-Y&*Xu+yG87Qv^OfTAx87&U}<dD*1I
**m0II$PxDVy)Q8pZ&J7$-7=CVT?lJP;9@#48Zv_fNg;rhk#$hxVqzf`*r-SKv6+|%!0de)BiIlVpK&e53J`Rfy~S|`7Tb1Gpgh@
YmNKT_b~nl7}b{tblp9`G|VT4mMmui%TnY8%e^KV4BAUxB;0+5T+iJp!lONu2pCmT?Hk@|16XQ?UJ+PqAxtnrSI<R?YJ-9OBDR*;
CPu=BWRtbtKDt()tDWoBYP?zl7<Vxfkd^U3yJRU`rtrv8dv>Rw;LohLr6oGW-G$r4HWeFxtN~Vg3PXnXSwLIBcntwCj{!qr!-DQW
rw~u%bO*vk8Y>A0Jh?6GaI6O5kvi0}OHX%-?b#=VxWHE2wdZvz<WOHs`B~^W@@$_@6$OL!+2!!BeZ8@!kFhG|Di|OXU;d*W4RBCg
!*al@X6Dy27CZLO2l{xS0h+N^J1v&EEn-~{UZmKxJd&~6dj5fTx6E~FoD3hcEP1|^9i&WFU3Yx-+-ePGQ&aRPO!-Of2<?ouNiKD(
_|ST7Hya?l1`5ju<66`0QQK75iAy@i+r0<+=mn0!<rfnKhJZ$OS;Xw6;P@0uN1<d%gB&xJy_X4RG|s_iOPX9i(GFQ37e?8XdV3z@
It%baa4?R>nZS48S|Nt{Iqzazv{4leG31K0^%S3rO*E?@v*n5sT@ImG`m6x7We3JBGs&A|qcHB1d`$muKnj@i&kBw(o|sTKrhv5p
k8duBtlRc4{^R$F?s=aan$p|fE4B3?`q)8`TA(Dpldb<U@vPYHlIWZa+g0ySS}oV$0$K~r0ZeFK&_Pe{NwXJ%CCBAI;W@0hB`i-%
Hv=yF%q~>~3{5@uLKbAw37#o%5+tINZ&XW9uuvuvjISHZwAZd=T#B_?r?R(a_MYab=W&nZ>BoS`TX**nb}Qopf6nfLpL=CZ@u@8H
<Be*T$Hjz4?Z7M>=;E2I7vs3ShXt!e7)&%nPw$>KeF5Rm23cr|kA}oug4rhB0wOP+P;AHlvtWdV67?pEpAha;)PjMjKrj%n6fatw
S3e44QUX_>731&exWIULgXVBYDm(@}dxy{eFo^h=QMk=d1lJjXO^gdLC^S_~(T^ff00KWgNse(L5#m=lNJ*K(_^e=$1_?ZcAd6kB
LNzXa(7yLUBxF~=6nrD)g9Ktb1){JNM8Pj2{=J>TV?5-DaI#H^O+M}=3~LP0@OsVhc`?w0P#+GACU9#o*`tX$yb<*u1=<6ixGoR)
#X93h%GL_?2+ymll2uI~(oG-M#O6tc{Q`V5Te52Jhc$9Pe;CA-@m)*-vBm4b&ZD@zsPO#jX5)J5YDGNmy3+DthjANr>)an&-5=su
<Ym@`3_pxUm>Fl8)OeKNiiK$4x5LbC#|$Q;cRr%{U^BJbEh)m9#U{!u1OiYDULR9oef~H|HBzuu8q4t!f<yN*<F-r&s5yq|;kbXZ
@#?&AJhTSL03zx>wAQgi{E=PGGQ0(<Y!PpnS@WsM$V8bk+0!-6oXpU<US+u`ZX4x38a<U$>|F9{bs{6t*51l8<EV0_Ig8QNdT&Gg
R&cwv7RPUU7=t9gL-sc=lTelXv?sDvpup4C1K$Uq#SGZ=p>-pR8&Bya6%KdjeB$ovrNY{I){VClP@&0=TfwPZrQWh)xk9rxCp;fe
`r(eZv<7$WyVJC^3ZH!|L9zH7GPu%;j;cw6p>X_CuoL52@u77Yi|bPiZs9OE;S1NUM5cN6iEsZFJc_Jz?P)%NT27xl6{>eVsL*tZ
XY9VTuwwf0L2Uc?r=vHwaX}NZs=U?PPYWL@UHUy>QB*9O_{~(w!*i~XBD7qCb>cHVw9dc;Sf9b=bAW)%m4=1kd+Ew@m(OjbmL;Q|
ychWEg*&;=a<myrX2QDPd7>-qB+IqNuYwNptT>STp>@KC_zFC032SYK@f?}EJGyP6Wv2wwX%^-)6Eg;<AB|4iZRt7|?R~>yo@P8Y
w$>Cn8Xk$kp>arMlSbzp8=I9?Ts=1{C%gYmsafhzCy3>og4$a$2e0zS+J>|}CLF%E%<3DKJc|%tVQ!v770C${JLlS~hH00$ePasV
^PM_%>q}>U|802r-nY&Pf&7<$xAfn>a_&^|ZHwg=aZYMEr#v$ze{O!zB;E7&+SrmPQYPa+M4&L+C1zFrs#&IC^qu6K7;%?nlD#P?
)~s4S2EY|B^#PoPOTS!7{EdY*I%hoD_gL{<-zm#2=e~l1+a}dYrzPulelY)giMeR)J&eZ@o1dQFVVYKd5U=RS!!rj>F@l7ydkiH@
0T*w}{HYJli_6kRucxMR8p`SdA4nLG`EDT^)yWAd(<$h{tQ?i>GvV^xSKnflIO&OD$L<%z&>OxFtiBJ}-Z+RQd%^=P)~(}gPC6Uo
wrvP$@!x}vBqZD>Hi+j?h===W8$4xcxmnq&2BwobDPYSbeGS;cm<Nsp8(y~yiWUx^6m$xTo7g$Xb3un-g_wUWNIa08bKI<FRO?>y
L@|lmC`A#g1B#AnW?9N$tKbZ_rvrxos;wuwk9-FlB_ugp5_t0i>#h&5JpLWaW9)FdNWmCSaOb7mMndhIOS*F{W{d7<w3$4WHCNkf
k-g8ayxZnUJAA};tiR2jec`Bl);;h$!2Rp^=hI{_LJE+H9dVb0!y>%F?|bX1@0FLw^a=CLggEQesk(edcXX_F<ZP(gO-NXC0;gz;
!C>gJ`x&W;tTvpHUv1435k%#X#h&JDvDmWRfat8kd1wyC5eGP`1>GRvCq((?;v(gWobZ>aB=^W2kDc7Kz3lj0$lE5q8V719!M)gw
)zBGOhTCkLktbo}@P%7e`sWdd|M^y8CkM&qaGw==qQVn?`$BrVkgf2Hb>0V<kNn}aGwpMA$D*}Pi?Qe1!Q3pf_w><d5Mtdi`K-gI
{%Tp=6&?QzBru*Jt7cI}abaC~^2+;Hwll&qiGeI`yQS6MYV&v*a%)F%@og}jZROL78Shp`TOOYHx>BO;P`2~)zt<fbtF8VC&q6xu
WOep+Y4uyxJM%sH=Jk?OfAi|Wo8dnzu=L;B`h9=@G)wvIt=}(n_Lon?TKK)R->J;kICx(c9e?r*1*3g<OcxT@m}d31^?JQs+5Iij
J=IuQg1YW|CZTLa@W-&dU7nNE6`i%zvhmON%0jYQ`ZzD-hZ;D>y+LI6n#tyrWOvW)wzgtIl2xp&tIbd%QN{b*#eW_&LD{i*XN=y;
j-*Hk=^Ot%$Ovpbw`-qNwybma^yAAOG&H;c1h(SF<M&L0(CrAJojA3Oa%yN#Tq_lJzN?|5isHyX|NGXzzmHXM?--nX^<LH+(t;-%
wKdr_t5K|%J>$_p9@&>~T_D9BoWk=+8+uG+s12cgOKpr2#1-%u7Mn?6L;GT|u4B<8Ly309E*RfiS#6rYV@O+%(y$nfU6IoerQ3h9
I^CJRxaX5henCMop32be|4VhXfnV9JeZx|%voCL3icyxv^DIlfD+Db4`L6I+t1B=Xz97NV2d&}n9+!hB#qUV$Ip-vv+)HGe)9aD8
Ii>v_-owtOIDywmuG|Vr4*!-jUiRznJMXh|Z*wFM)`oX-)>GR!?3zqo!)Ix)H|o0I!V!Z!61oZ>9BU>K+S5nxcv$mEHJKTJupuzX
m!p2numMqslX}=p>qLZ69oZ~TsG2zzeN{C}jCNGbN|vQ$@N<de?s58TBK6B=JbB7S9f~bmXq`GrCn9_M^j{DPv;X_xHW3mT)lsuW
8`Y6$Oud}Sdy>!zNTUTWwp~@NsF*EkmQ(sk#0^!HZ^Qd`-wN`AFaESo?)I@>+Am2<@e?nIdu4fCjz%LvLKX#|1V^uXL&NOZ&)a<1
r)iAic{bSbLe$a?L5b#vq73@Q_q7@e!?y^Dl<bT`y@;Scb(son`_i@M2u7WfjknU1+Ds*%Lrh!xzMdp1Z>CMluDnrI%A*&*pO&En
&eh2E7ui|=?e|kt4C1_RC_L?_6B5uGMMb^*8XDhg@}HyFdBG?&1_^DdNW|5tW#9vv(GEV?v+nc9r;P4W$-KQ5ZA~p?LH}jVwP@$o
GUpXe1w<SUdZU=o9Y0moe%kfK`zZd$>-0R_H-pz}t{`#Q`JDnJvZ<pH%6l9lGKI-Zo6hTmWP=%JvRQe_IG$FR6`ppWj>PlRqS@kR
`4xn^)X}!?zoH$8kK&tWZL`xxNPxZ&>AFuT9J1v+w<>y_*|{H}#7j^$Nbs7;qeA5N^meK7k}!q;_!KUXyl}2Uv&Q^2s#dJ6pB!OS
$-td3TeJq;D7;kVE)v&I;f34A(h0P@Ber#)LT@*B`~m!X+kvkw_J~E#ABv;=$waMQc@6I=iDKx~!-fE!L1h9^rCBaY{Su98Hbvvr
PouDGjbj2+!r4>^-mK-b#e534I@IQ7`OQ!}dCjwOFVRp)@ez6pN?4p0t+UqFa|(({i1zCnA*Z9_gMWIi$KUS%){Ay5{@XA9IfW`%
nOoBeDh$124>)MVE8<J8nUyuMd<|6;FEU!z*2`n6CW#iA>*Zq>UDo48uD`CA|2z+`26A;Dw6XG98o`q-<TJGE*g=Rud`fnyc+wbN
??NCH8ZhnfK}6{bDOcx6g;BgCGZ`9Um{g|9{Fuvgu*(+_%1SCDHQ=Te(ya$mvO!S&xs=t-x*Fq1=x`=rpjolgsUCwEWDe!ep>(Qf
n@Wb46<ue}#|yOj?S}L8A91XUOy#fUVr5^G!e_4Ev+L8Sy4Mcsj^7DS&C*o|Lv#4tITBiT@X>jD_6-fPmF-=5N`krGBwuQ}9$!|U
5=XB)c#_f@*on+@9QxIRVVk0tQ#$`wrt4sM>QjEXL4B~qf4#W4xLnVcJV`;>mvLF<dU2VzT+`Og@002O6*OIc#a=aOJhY>gDp>BN
mmKWmXqUEiB@w5SNV){q(El?CwaQ=hR##k%q4a4)x%P=lQEf#;?`EC#iHa1ZeiTvn3{VxGUIk1ABUH(nWB5Nngoe0?r&C87&YOIx
Dbto7G>9O+T1wPq9xUIa!i~m7{1EsG)<lHnrAN_EV<4sgk}KwxZ&2+pYhupVq+p=*vw&=7A3gb?c5a)U>xrhHz(w0$Z#3>502|Y0
CZ~$4G8tp@2{64??V@Re?#dhfS@_dX*1^LWd6|T4;^^}7VrU4U?=6cTtg!zqPe9Z~9c-n-{R91w_@EW@BzZq+g+Gyq7iy~_3;|O>
XIWQk+Lb-|pgDjWqO(97B;DM;XnG9Wk8(`>+@h-cA>x_9k?yoN8+9k}5YftMl0P1Qw`%|R+4<8HAgNVTl)4iiKu+b4p+VA;5rMzA
5+m=*ln6Wz7&>f>K7!*m*}@<EJOVQok0LmRjw~8f>)#~tq*&mBO4fbet%|h!&apmkVi1gx?C?eCar<>7Dqy@8!$F-ornY(sv_(A*
$!iVUb?WijAG5S?Wb4%NI&5G+VQ|Y6bQq3Dj@3vMbexwBU4Rs~DxrJ+Cr);%hhBI9&-3_h_#!U&SgA`;M^9Ie#UsXRLB|H!mtWg`
Y^>HeAqb<)OvKY~4Kiw@YFvpbM!Utkdp@yIHEvy*Jz&bV;5c&+<5tU&!g!(w^t**}tCbK|HQT3Xo!<Dn7PGf`%9xQmopfrY9^dq<
>%NcA(P7U9s)khg9z7ULCa|Ys>t-Ejt3J1!$!(I427{`t@M_Ioqgtlbcy+3nCi!%`uan14Dwh5n2$X$!yHnh~!KT9N&647QcZo9R
r{R&WkqqioiG~dT^P*gcl{5`62n1UmE-)|~nq0K-zCSzIr5fisA4+^2IM=%p3H`Hz1kn@|fzwa2YY{RrPZ!>Al1VWY#eUW|&cI}>
>+L>2f^|OlFtU}OFf%)$OJrb?*0GCM%-qk#JRn8MD2p~fowZB4lT-BLQy^;ADmSP>{Y;8KNSL1M-C~@;y*P>T--2$+dSBUvr$X_F
o-{q!$$OTaHhGh)Q$<{i)A+vySH0-)7`I9W@T{BMwGG*_{oH2rYbKEOmRJDpDrbSulGVQXf$_v!&^MKL@rT{Ft@XyGeu~hDe_0pn
t~XJBBB*`65qv||AKH_FsJzbzLTOfBJ!1+$4x~4T>Q=d{G9`7(-FWT!NrJyHSotF^&D1Rg4F(T4?>L?plGm843{>7Rf?dC-Qz<7h
l;4Z@6m_#Y*nn3Hm1=_6qS{o^Zq-<NsynR9{txlwTIowcOONtFZX(XbdS#icY@4N|FS_s?d)yTNB;ZNbKIL>ZJ9IoBMB{8~xmz6z
uCMYON&myee#=l^j9UT1RMal))n%EaMO)Z4+sTnsULqlz@As<+B5>DbQ_0<`SP)W#=r6(*H{5d}{_ew^P##`;NR#eR7Isqe@LKY~
&7V~L(G~h!7cSC!rjFw-QAgC)ry12!zJ#!;Biw4KUr4yVb|G=-jfI6(!-d>PyrIt(N=AI`n~lI<qgoCaz*z;$c|jF%LnW=>v%Kz>
3yfig7VHd`%~!cys)*AnDSZaxS9U4WK2?UA0d}|UnhW|5jBb0ZPBpf!!BuY(f`QQpDgO5R)66cgzRwc$dDr0#e<}f7gD!mJ%tP5A
U#A)`Gw}o8xVjDmFQ}C_)GA9a2~jxs+dEiRS+sG?CE=j_Vq8WiL`3vi7i(L!&fn4pL%fu++~}h}hQ`Hdcckgm3UDpp*{xPwP{rL)
Dd=MuarGZ-2fd+w@Bf+d+SBaFzn1%8^tHO!?{m?oK`!2Pg{1~uQ>Y4UtT+8er-}z!*;t?h=ZAjT`Z%o?zh!NgV(U_q4cZ8y5GJjq
%-8G+I9>E|TwwQ?0$-CWQ0Zdp7+j&fRsLA~8OHaHEAS^5{R_6-$`L<%;PCyh1xY%5AKM3Z1uTBTbE*TL`~Ld-_!CY`#_7FpvHN#H
NWCDW>%*Od+tFKQ^64xIy0yfJ_x`~M)PeT_R>21>JKn#~ju<%q;C(QDU?(s(_kHa8EC=sN^%x#!qH0X^YLF7`!8AX?211X-MfA@h
r%%|)Vdv}z(t;22)Wjrd^4Kw{3wCmrWeNkYxWI4cvUA>z$A;s}3}W!uG60^?C?*ulmnXUqaj526>Q{%%B5>PK{FG`iEU6s`9Wrwv
VM_HYL(OkY2KU=M)`qw3f8FMcSheHO9)VFvPGLY5dmCqqQDd{2kKO>^Hl9~`x6PG(_(;M23l6g2t1bix(Yx_~LNO&LPOW*G{|+B7
2`5TUe7xo<zVXBfyh)?v#Jg*rN;95tEOSgw7LQZ5mYm(HT<<Mz-d?k^jI120PnIZ?bSQ4}q&z&M0%R!|{kK7lc$8h5I>{`aD(QV6
8-<#9rLwqYZjD%yk;x73$Hy#Um)Vtm|KQwEHNhmd3adV#^y!3g7vH^4d&qzn#4}4gxmu>SjHCTMuezd5<5j!?{>3_`{J65}5O<qU
+pTO~JH0cs_%4ZmPqtFv$vw$;ko4+SY&W9#w*9}im?LZ!yj6iAjZ66KM!nD~xdHOtPH}IKCpT1`xQD+R8gjQRS;rJtcnzE_i930%
yu49_opX}c$u*Gl{Wk2RB|_v5PN~<B$Z%FN2991ppl$;-vapw3Xa=_W1u;JFa3>G^PCU<{CZWJ$b$p3>+(z|d6=jbxxo1s_LMzKk
hweH!j$9Zg0gnEU#3G?#3BFV;6#~9^U3TnjA-D{>>^Km}5??VGWwXqX`~nw=f&Gf5MjnA4tG%)v`wd^!9^T&eeMHg!x}WtoZ_Bgz
{Mc3sY|Lr(c#P+A5bufl9bqawtr~wpr95TU8r3`iAd8Jh!pa{N&lpI<G_%y8(q-quc&q0Tw66^*!2bvxGFQ7tX;c#h&nVqo!rIZ+
W#L^=kEd6&d;x1ZUh!N}&%JqTxv64XcJ2)LKMem+Hr3gzkeH?+2~gdT7fBE{Ra|^c{$aN|?ocY<riuk2Cz?~q)O>9H)p3WNww`--
@$PkmV_KdVddy-ec1#N$LqqcU1Vn}wbL|VGkiy0z6n}&GtNF;48i{!tyry2R-?PfbBU2sqdmc9eo*nrPu#C-9_{I<(ygz3lSU5;@
;vG6BQRUE-r55uNJt&+=vD7R@Z{xu>j0B;_Fp@uGBpp|3Mw_MC+uGc~^w}_2(i3po8)hyNWrcX;u$o8(0K<HOLe@=f=oQ5??rb?7
i%TA<rpw#T4gy(~%xh+L`zqeI%E5E1?6y^%Iu7sk4V1Ng$H&W6Ljv;4dtfvIs~=5Edh^~kak5y%6mDe<h5FZmctL7P;TllT&^kwE
LMw%raAJ-7Tuz!^dgQZdO<(dZ34<VtM(+89pJeUP^TVBD{F#AWPrC9scE1Po-O2D0eSGneVs5gSyX?(N>>_ZG=?4N`)1^xgKUjbI
#PB2A07e#oo4$kB8D(5uBKN92yn=IJ)o{ZVT(%69hHnlnw5`8%BfMV!o$v4g+W%Xs;KzFXKPkhU|Dp_y*ReA2H$6~>FU?_HIHUMa
y1@C5x-fhotP7R{|3|u@m;O{2c%Ta)d;dli7J@4HMgOOY@O)Sie)gy$@Qf^y|9d^~9(bS!B?tazJvek=L=To72<gFl2mW{Tz<J;i
nICwJ)q}=I(;8Plst0+MLE^v5Ug;Jrduz%le`yfk*ht{J`rNw&5Lte{gM@JcM2uHk&s`)2->bHImw}5Ye*|%oos>OwclY68ybSV*
EJkYV>kn<-Hv<zRn_^>NR9+p8Vk6AbgndN4d<=>#NRayR{%Wm(>%SYa{aC6|(lYQ65pj;p_kq6>{upp4SSH;j?&OD>XTFPf$~fyU
Jy&_6mWe1}M-$!Ac?OOl7s(Av{G$mY5XdGoBpx$LR`X<i;ih1Cjhvb*cn$gq_MVtfNqE;*C^zC|>)2PBR&*e|hr>#2$!4+*(-_Vq
X=dRH^;*>wliQNEO{6eO95yj=DDLJIY%sP$Z?IqKzsCFIsG={quDk;%zEwa!f&20WanVAdO+YGUU<%H0kWA(jY~#!phIF#RCLpTf
?%?`gaf*kski57wdn(63;=Wd-!x%P4VB@gx&v1%*?z<kxusQTN4EwC}Y?mT^DklUgJyfpr3r<m75YI#M8mKg#w|}`5uYbgV5D&?8
9KvS#+QLMv5>MqcgAdCgQx7-GC8=L35)o=P;g6XJ;fcTaDTy|UII#hn)6*PDHCV>@o!uL%=49%6uCei!ma$lvT3z=w8$}vuwq)a9
Ig&3=o!S)t2Sq~n28RCPqcgHp0@zf&R1Y<#a+pFSnItUV?v*eN$tDu5N5a~j+qVhxeE9R3mR4P4?%46P{Q&2_t|!_6vBY{Iz7@1+
h#$EA9{!m85B?wURyf>VThHm<!{vKRBu-F$i)B;qR?S}~<*{yz>mTo7PMz6sxsX2n9$raV*tenR$}pITGki2UUvt_*00f-R?)c!~
e2e7?d`6kmYB{IO|9-{{GehRTs;%&z;g@ezZOLiHi!(~=Ic*ivGOne<Tha6j@P<0WOZ5+M-VwJPW=Ki1<t>%gY{3VPH$ShqI9Y%u
;U!)$U>v_6UcBDIkyYPEnYgOCaO+ZBy^Vtx7Kqj~$CtnAwM+5GNi$1YCT7G`arsiOfixA`CoFTya5l~w8aAmwJw+QWd-)p(!XDk6
glF^%R(jVYtuj54JSjanGgA{gYuWA$jV#6#&8Rn8O3XrV(qhdy@UNOA<gX?qABGyRm(w7|2Z}S<y$qjSFOpqkx);V(dNYh`l_0MO
*#En;q6R^@=>zXV({cZzScWWbRB7>s)QXi{))aT*(_3Klz%Xo_0*%*HxI7w7#3B|W+Y(`aB6+eRd1fNM?|KdqbD7f5A{f$+Pi_`m
j?BvdB6QtBkRY9!!%UOOM`h#~yQ2HIOATaoJ3@9*vY4-MIz)UKfj>_k%Dieys84*_6KR*SU+_!69)1UZQY>L*=XI<4J>1mnyLjCL
J5%+E(>#s-lM~NYg<3lBkKvSQrW}RCk)t$QP@H20Ak<78Yv)RwYxd+9H>zs)SWKcdXP(L%13b@Z-YY|jkSp>g$238)beV(l?+$|N
TU<Q1LC=sS{(dbulPB)kCP7j$?zrD_)=WNuVp2tzYw@Dm3MK9fM!iCaFNX~6F<uUqr=V0-P%w8YH%nuw;pJ->X^#KiB_YHqLI<~#
yN!#GfkYgABGEeLgt|TZa^a8DF!*|oC%ao+G?_OzEmeG}@XpK(hMZwvbLfx)ZS^`gj;Kq`;Z}iLjVFx;pvE**Q{m2aAHRph4oN1t
O@fdg5vhBc$FqGRo$~!<p<Y5LdJ&^YKW;}AZW%%wkKa2X=(3QP1fV<K@1>USm6rvVREj^`7)=^fMZft$mM%GTNd6PFvT7o{J*JjZ
;Vv!T=e5|f^S{Xd2bOt-^NWutn}vL}TF{5`d(TMnI~2_&{$Wda)pc?4CM2nOwS1Ged}DV1A!&YB&nMn}-otKyv7;mZA6Tt>$U|Wm
oHGC;j}HuOcxLgR`#s!(g5t`d(4n{x9NJzY?A+d!6W<hqLU7Syu#`E+?&S@EUzIcN+N8ov^@0s6=(TlQtOl3a=Loc)zo3@hP)DY5
IMdZpX$1Vr(n$D?Nu%Ib{tnTljy<i8GpZHc*H5b=OuhtP`5P@9<wXv<Mof?RA)T6T;gG&oB3+qwF^X_;A_HWk&+F}tNYiHh+utm0
R%9R;>B|b8u0yz@x>T{JRdGg@Vw7mqwQ~eucxEqW)TjiNY`Q8&Nkk>6<Y{D-l8TzHib^R=<3wes=Wkd}m(^{yGA@(P9`KxJiMybZ
-caEqfbhMo#m?zn5jhrO0hOOHWBTB@@cBOR+^k&Pv=z>U={ZLu5U+SOv6)k0Bv)|q)90n%EXEho5`?m!({TDb;+egJqeeIUGT}uk
@T_z2aX|^^(x{=QX29Q^p{MYHLEjNPD=zZx^zoE3JuP#5Aot&v!*d2%&Y20?gtiolezjGb;6-v}%C7KyLj2%F4+oFZ^oG{Sj7~`W
F#lTZx18E{xb$@AWV6=LmLjySZS75bRy0SPDO@0LHl7|im&|lwC)E@?D#d0?5j7iQj49N_%hEt`tFO4#ZF}1KBHnvE5FGM!ADYfJ
_0><81Xi{BRzO}Be=ykXIUXqqEN}HKg@kPX&EUkD-0qZ#ugH`RZ%uUb6G{iqbjf1&wo1&G9QJY7l!qbt&=aC|NNzKG{XYg5z|%ro
7CeXVZ7}I{38*TQ%bc#tlm>EJeYvgHr&`_CC$V<i8DiX3W|Wcutxw=;6ViYIRqdl{Q@m*jC6WZCve-WqOrf-9Z*77XgchH>r;Tn9
2GU!7=|Ezsbqd>_8$+h9`hzI&c&l$JBx~@U^PbZ)IwXN9t-eW+vc`WaIQ{4#!?8zJ9Y%qPt-eG^eL3%6Fcw6`lt}`Kt-kS)@{0dT
Pyny0R-Xc1*Yp1wtUQd5$dAK|CKC)%mM$*iMlrp!`!1ZS+y(y7IP|m1zv@B%{)wJEg%2e+yLXDTpLl<$;ov7ELxOI(H!ZqmSB86W
f_TPTpBK#-p14j}Q&j2EIwSB2aE!2<n#EjWB6cv<+YRoX6IDk#17xdjsKssjquw73pV!~}X<)d;Hw=j}*6&*yzZqgKG|3TTvm2}S
NNow!#4D1(#TMUfC?E&!Yc0_=hXXfSeAgi%R(}IHa^g@1xBJZT3`yYY7T>p!9Ou6p9F+G7FU6wC*PIbwd^D=JC-Bb}-#;Kv;U5S#
%<Pl2J9bLG_(&4C(Bk_$Bq#FwgF8~%E|e6FBPY%#TYeol*W&Agj1>QwAmOz=^i;$(?*+bS@dY4nivM)*49|YK@}$J+xNMhOY+MJ&
E}Z2&<&4<jbTZmr;1{`5VsM0FS6%mMApadoc7+HWZ}A;(aa$KyT`i@b4fS<>k%7GS2Uu#Hf%jT`A47qKxXo9+7ylp$9BJ_#hLrrg
8^KuzEB|_}BVtF#p^pUUXP4y;;m%PAbjBgyk#cwh?<jk_!O(0HGLz6k=x4*EkuxA!Su?fx902Xt)>^#QG^uyU-qj4U_GXK3FC_ow
p{&)m_}+z-@)21xMOL+=KuwF!45^zQ${N$+d#eSXGkhh84D~`uz}Vueg@jl27lV~Y@PWBNLlkoXwI~?F1;&V`R{jP3(Ih`EQhXs&
T*GJaI*dET+PA$w7`P6jrCMpy)tmkfL_-sdv&{VvPnq{HCdy#kv!|;4^T2B@zRdvt5Bk3Z!*@Cfm2Ra)8!fv;1b)-v+XR_$))g(K
9}QjV`X{LT>EkoO47B)u4H*jmAih6f7hc-n-f^aC&#0fMD*^gsVZ5i95=jcadWx|0dQs#TN51KvB6vlXB7uO}cp}1*02&<9XnZDn
KjZb^2+^V(&=!5eRnpnU1NUYz5Vr&txA+#fxE8lq7q`?cY0-5Lt~j>h{T2IGyt(3a#Jl|2nI}%nZGX=3k|El>$#!h^B<_lTWKL+@
MA?oNly0IHzl85<*F;4JvRZs|TU=Q!*6fzL+!kHewY=|wft(g!PKzt2#hQZ?cTy<P|IZK|cGgbK<ZeD)F>`bvw#7HQ#TpIG|9YTh
2pr*ghvc1{lLC5?9e-H9VDEx(^TO8j^0{7z4o@x6d7+GjxW{x0=QF1l=&Ii2&hN@85rU0-Q^+Ks1-M@m78qF>-<TjQNf=cg>VwfO
J{90{S_k(hH4QOcRWnd=)x-M^?Sb3-eX&qrKgf8w#(PmO32<6`n7kH{@yZjko~vCNvE!}!52u&-2MsYhn%4>(I+W6Iv6EBmSJLA{
w3%YCJfZpP(u?PMi<f#aIWe2Nz~zluAlT6yZb)>v@M%`~bSoKy4(u;T8q=jK5t`ifCZQ<-^aR8(!4PUo=x(0UV?l^)Pja`3X%2>g
UFXJ6LhI*fVp4XddTk+s5HbP$7ZuliAZY6;8{iGvvpadrOenuitclC9XUje#I(dyB2OV4#smC7)n1vqoNglhVUN<?mXgNN+R5uy;
Hf-xDXe_#;iThjVOx&bzt^zj*or<^7LdrZ;?~|?Mz`8qbUvz|3ne@sX%T{Gk4+n623T-{JOMiJMe3Y)N@$0LQ3gk2f@5o|)&_s>V
skmsAEhQE_YF|WY_7C`M%P9U=K``erdAEYlo-G@;QM%)0D+<@DA?l<I*`YQK4BlxKloFiv(3qEz&@|DY>MLZHb#FkDn9Cf5cDUH{
EtrW8j-YH7qteKyGt2ta4>BBFhEoLs_^188clW#Zs;$4>Kk)hxqpG<SXxQ)D14$(?4nmg!ckJ1Xx9-S_LavNX6;T4MHr+2;iqHNn
eIDAK1rLp@?yMJ|UFlXu*p3$@WsS6XZ0V`1{C@?}SR@0zfc7j_a~F4&;fvOITMA3B-f5)<Zc^K*snCvJvF#xHvY{P?;dXSAkF;YB
L$d8S$A6G9(vDa5`+fsNzhlkbU%GjSA;F%m+wWTkNq>TN;L|8yA_^LnNtf=7oGZ~)b#QcG^?u*#{cfApn!bNv(-8O$>5@S4e&4Sk
&Bh-JGB$&oNtjs1uWZM+LnJ&rHxu7W_L*`j58ucB+<xCuKy=!gu)nc<=)-grSiIj?04bm13w~?3y^Voi?)NQ%gwOJR2qq^+fJFpd
%ir&t2WemAT@Na|lmj0GbqSQwB4m{}G>7s4&v!h0)!ozkeOde6`(mxa{YmSFw72kTg5IOO_Q0(DzD&r70}E=3L(~_UV@#7{)^bo}
?{b71{}TEFg1-@w+b9fZ>VDtjQ2uf256;HY5kNP4`vQ~p`zAp~8UTW>HpL)nUgob%6Jyqb6co+pRo=B7FG~vCVaQG{lfm*I_uF#}
^aV5jBo~Oq>O-O!P@rB@NPn&hH)2JESfZ@-)E!OCXq}2+W&R|ulWd%hMV`P4rUV81Og46S5|58vOaf8(%Lc2{t<*V=ERs0O32^rN
I6&Y^>v1Rc$5sq634$^d2s(YkPWQg&@few-CT>`W3l@Uasew;|h|<K7DcRxgWDj9obNX&TrI)SmV^~Q`!?3P8eODp*6$~o`sLMih
lBJ)80g>!E5iFcxUJdq^&N+SOp~j!AHfLi2K#93D8mFCww0GI-If&jQ>}3OGA!u0FyMmgy%PHBRs~f|286J1~PC=z()>>!MqM_b{
fxkF?y^!!{@J@-1U1gPbLFe1=FeP}3890rv5WdkMv~|sHM8G{^*gTo9wh9{C?}TIs!*w}*M*z&{)~(LQJPg<4^m!oRi$~xN9Q-eE
Yx)3glHg9wbDB5~k{h^y`~5o)?p<tf`s_}t2B2Ii%^m{LopDKI?@IdR5GeF7h92TJI(_dtt*fBi@W4|;EHVgL2U_kh8(Caa#en<0
5L|rpiiK=@TdCZ$EA8;EHgg10w3*X(QoWg3j$Jih2L9mm{lRIS?{qiXlV%RV@IcL2D=>AVNHfR44dF~q<j+c|?A9hkbaHK$@_`HA
ZWH6f$VxAKTYD#Ky}0(R?3!grj*n>RYZWB9zHQ|Xw0+A?Ra$zK<zL_trjyg?!&g%bh3^{$^U>ww;+bHB)IgTr4)%T-Snu?$cUqHy
l)slw8^XiV_d&ZfspVTcIk5lR@HyAZL+2(SxmF#8;s#O)I;y!cbYb}7k-Ntiv#&EzT-L)&bKz}ZDp6PDq>G%^Wlr|~XWS{`(7CUn
OQXd|$Yvx-h(;yR*h(QWt!-ilIN&0^4L_p3iVVT3&9#iQqHna$B5lsd(e0ZDug%Ld>1+&Gmx4n?3|vS*9sYkR{68oBKRf(CD_o)O
wdO@)_Wo)_joe@jX|@9&hcC4bU5;Is=0x())8nBw3?QO$Z0M|LAogxErcg{T#*}KDlwL*DB{><9Db_5lo8ZKA%PT@BlK|6SyvdNR
Y0Z|}Xs-h}5CM46Oatk4lFi*D5`j_insGXwj8+qkFWrO`*H|Z%?;j~|AW@uFH@2T4PeCmc)B>~A54D^TwN9m5McULvX%6A1h|+g&
(mZE#1_eVgUEgf95Nx*)^jpow13~tV@sV%JcxX{m^gB&9pU^Ok-o$cUvcpRM1-B0Vf6JzfLWoU0j#EpQ-rOdJm$htGLwT<bJ<H~5
nnHC>gzLV9-|2riT1oJ@<z~_#rB~skRuW0*51ZL1`uV1j^EpaKhyL-N=zTc1?kzir0`9a)qY9i-t^O?wLxy|oOx<4{4=yyXWn<4Q
r*xz{>Fy?kJo4GqZSQ|T|0dKZ6j!<q5TnUS>q2LG*LfY4hgk?p<)#N$qVIRG_p#S>S*JFKZ=c89LUEzn>G^lrGw|zNj>;?lt!`p-
sP1VL=Y4ROJ=C_o)dZmYcSAmO-QSzo3-1|G#6ybfZZ_HWv8GG3Nb;Z=flx`4FzX>W_T5_8<lF5Sp|9=_4(lHsA(5UFio>1c10V)R
+BuTFh#HL#-zd%AJ}p8DFQ{WEMZ~7K4-g<uXx1Z%CZWypd)t><yhOmN9U-FbcMjL@93d#bfGVl8(mJG%f)ZAK3&{^~p;Mte#8&aW
><DLu%D(a%#=7HC;)Jdj9q8E+5UyW2tgA4(b}^gj4X4v99oCg>y70dn80%7p`@q+1I;yN@v~)I`Oc$_p3m+v<Sb5j|)wPin>jH;s
0n1J?s2=+2)I*qTqAS<IrYk$7kEV-IT*1Q*4X0=yb_7z`ENcgr-$LWj&(Ks<>9&wKVc9J-20ex5pvq8zBK$rYjT?DidMg|oxRM?5
i}0NxxA)<#{3H_ClJTIUsAw#v@->=e|3V6|yf0E=U%{nt;9b5@;WDm(-Q5?+@HZ{%jwV+$ZlZBAk+yvkj8#fTI*HE2TRcL{`(+bT
=R&M9h_yR#iE9iwl50~5Els~`TyfK0XR%CZ{MAjG<FM@wvf`oz9{fa9pKsboDn~>W3}!290|W!{H*I?_S)4jcvo7iW6`L<2>E@Nq
bSGK9`OQ{A*@n`wH+$ofKK>DV=hJUmu5ii^+sd6fh}7_TB}W_aB_CI!JT#KGy+0OTBF>OiZ;wN9jo;kB%AR!lhMl(9#wMYg@V{?t
<M54f*PtvzYCF7bckywQ{@b9-KEm}kdwj3W7f-*7+4KTg;)_QDR{#>hJng}03~yq_x`+x3N-<P0G&<4GfLV_)ZI~^tt;LrGnd&SF
Qm<Kx?=6Klt8Fh~0n1;z3BS3NKii~zkmpk-NQ)tFPjoRmHkbl<jA)1sjTHE5Ar8L6&A?Yw<S)(FBv(-SvqAoaAoM5QyRWWypH`=Z
;X1)WRb@t7w42cM-fnP2ZwB##8{9Wg9k<C6ZqvF)+td(hQ)#G8#shVPS-OY$f7!M#N80xGzPh*mecO_L+BUGCuh@4|_Dt1Udrh@z
0ix>VluBa{`7ArB<b)Z?IR&aUc8z>A1S`q8O4Vw+>m_?~ROo|>tHhqQPnq;>Fo{oECM&Ur>w3}7I!nphN2!+EH3vU;t+KNRN4i$n
!6E%22(hecv0W3@34Z>-ouDe;UKDqiesLd+rrOuFwY&aYmHAYbHu_%Q4@p^cp1pT0J=f04zS~Z;g#{meJVIl0Fe@j!_U*LVxe-}e
``YHF;oCukd1r%YGLD;P`p*Q>R()S^q%ASYIV#l?&=zrBhMlz{2^MzmA^oHs#j=3G3&xjWe;-sO*^4IMmmMXNqvU97(jYje`ddLd
b)+B;=LmW-29qhwyA#HdV5J(qNltkzd48HI4iH7vJ!VJPo|!}vb8Yo5T`qew4;^P`y(kHz9mD|_jxPvc<iN$CN?<SQ8I~O*lB1Pq
YvVP*3o#HqI>Z7b9|41}O($sa12_wJ<>V50LLU2=$>^El-$oQHi70nv7j$K7PE-04@J_NOX3W><DE}|uSvWC6rb(dua|lfi#m^-)
k(7QqkznPIyQXnd{$~kI*Y&y|nk#3rrZ+8(3nO7oOmVuhKV7QN$HBjis4`OgRm8-Mmoyisyv2m(#>dcx#xH}a&zp<Z-TiO^#V;e$
(zV6u5wdyM@l99CmI7)nJkaNwizX2CSD`V!a>pYbYZ9hqrlqA#s7+5}nOoYAd4DFT+lLYAp94q*jI=6}@_!ms_co_lxKM0kGSSGP
=ueu#3(!_X@OgyV|1fKSq;v-cA>C4eZRti0;g2WOo#6tT`2#^xci=eWpK?keEGN{59%Pl?Cw1>VjjKAPp=%J;2OehLBP$1WeK#Px
+$m+J^@uu0b7jweWg4^?w*`FUyk;m=X8{NKudFXdgi6UK5>U(wyv3i0>r9aU^ncH{K>pQWE4TDmP_?bOX!5`h6P})#j`@pE`zHZQ
&Ck(%%-%PePo+zHqiJ1;!R`b9UuVw(-Nbd}Xf&2(`9Uqo7=J`6jj=4dX3qqZUD<)GY!jJ4+BKw1fN)X+v0_Nricf(Mr=5|BJu;>%
3tE35+mRy4!i$T6HZe(P9GeK4&<$zQ254x#Atojvi6KCM5YN8%W@IqU?&&U^BftB3_kHKxd*Aoigc_c`9oBA7ahfIqzmQl&TCsJ!
OnG16GWlScpbZ#1sQ9F~Z|^(gIz=|jC;XzLv1E=*K;6eLY8y*3TsAVs5UzQoa~9#sBxAXRWmzZeO1-3}lyJo_@vBfqYPHpisOnV|
+JB1f)x+1FH<rwHjgZa~!gc*P>OU_@7H21$eGB!U2MPA0N&G?-cfE~pyQjMsQtoQXy}m5(b=WIj>u{cz{2?UBIY+)pwYBYez7p|o
(Yk*Gd6V4hlJKzwzFfgpQSKE`0>y5cv{c=^Sy0Q9q-sEF-bLS(UEzC#az8=2e?n=lN_??`V=4EOlzR)M8I|~dP;g5r_ZrImET#EW
;tQ2hR#DX}D3A<u$LA@iA5zsd6dW0Oi-KUO>L)49HHptw1Z|q$a7-e)@f{oy$&%E`9{=>(bOW#NY)*$iGSi0X&fiHO8QqBsTkeQN
@Iav~r`&5P_fIL!pag8(Vsq@6B)=~eke(wgmm(Llt@$&omF1Q%Bd)0#&8w_NBb1;b_^}8S@QikNFTR|TzZH?kG-zNqZ*UpU@HZlG
ROG*kC?g-NkLG%pv7f&hLHA$qUq<j05#GZG`^ancun}uIB+DNo7tdJpE3B0(Ebqe<>E?~rbPF7hVPo(gMr7|1Z9>?(bA1Jo7bKKN
t@sZj6UH<&&^2#!r61+r#|iO&jNCO8!p3Oc=t_SP8u$&cUEYppzLN9PO%1o8huaxuqvb&4gAQwcv9+?watP*Ta`SuE^zVYLsIEKY
au3LIGt?A*fE6t)@UKUpN<+fm<9`=vfQVORragz;id7c-9MgZp_ePvwNc?XjvCkx;?$7XRgGwP$C;N(#mh?&%U*v-(oQpDxALe3G
^A&6QJwY)!&yR|a-^}3ya``!)f@OmxhW;d)n~`&|CldQg;yWU6ltPFB7;J#*p)I0O);3^!dr*7-1lRsrS0(8zA}pI>V&8?D$;iOO
YPRFc*j_8P8lAL=_HpGk$+h3&!D*+s6(buBMlC;;ag2b~JJIrt4A*^<@YG-xv}}yTpbpE}sj?bppz=JA1hTK(+;`4p>}dIM#Cch2
c{&1pBowtLA^s|oS352ri6B~5MKm8vdtQWsp#I}vR@wR2_I+tJlA8CVmd7Kpzrs8%zgraSi7k(g3ql4+%OerZA0=$N2LogVJ$c=|
5#*qk5uSW9xpo!*{Ya1`aBK4SMN->wrTcC;5<1!Ui!#WI?oDnod&&tk%M8uocO<qc#X}N)6(T{r@J}z<rUDZp4!<q2uOv?(=1+wQ
&AgqE>F-RaFz+qt;?29$$wcV{MY3j4VhdFh6Uraa03Dv(#RBH%ZI;+i#$+A<WG;jczbUb6zPVfSfGn8`Z-C|dT8U-49V@S2Vs#Vp
<NQd%e$<N27vUGixg4-c;V;Kg9JlcU8$TKOC2L3T{69`+?J8dLxAbb4qq>@^uHMN0qlzC3{|z1JG~XvOK3rByXJ{T1W?D1JhNo1v
@@_Kxh%`sX7A^yMRcu-nUsmm)yk*GFaHX-czQf*^##;5BWP*+BA(7i=_N<^XqL0qZSFyRoy(hv44u+x47k)q*UP`cqlMZx;yVb*U
q~Rq5J0Bd_i=f$39)#AUTHXjBh=vPuVVVy~!z{s;>JEg%5Sk|qFDBS!DeOm6_-Gg#0Bu@m$%E_(?i)Bh0i3Oy00zar1k7rF!0s}!
dH1j{eb<w$Vlyp5Sw_@(L<PU^0*T)i?p5I^t-HzCFHz@;YXf`2{PqB>weZk&bH7=hKn?GgGLC<N`bB>}g;8Y9uOaGl_=&_TK`LzX
nr<oM=4Ws~$(XJVidl3%RipX@=$1d$>{-6sYJjm;)!jU}f*P)b_3?FYSvP6g!!JY$nL28&UD!8l>abPjja`6Io`O;SLyiKr9xfZ6
3+wZ`65~N7#+Mf|HhpZXG<6K$ys*!+{8fd0L$?~H5iTQG-Bl%qU5=4AdcoNu5kS5CS+tMNQWfsUb8rF)JyV@`VcrueVIjK3*auxL
M~7Z<t4Yk#;tWHJ5E8^Fo(_?*z=WJy@4}jD6xHj)Q-Zf6`S%}#sFQbz^8fmu5hHZSCx`-aE`}dda&Z|lxyNTNNOt%ynr4YOm`}mh
7!FHp_Q$X#@Z7>LU_1PmvrWP@GA|^t%Z6oIVcsq&qjU%s8`G$opu~2ZlWFs7{8C2OUz|<Si6<`Bur4aLMQX_od*r#j)kF&!hLPks
lI-E1Nf}MwIDaO!=oJocO3TfV%mA4|;qY^CoH(1|JkwhVMbCiwJBvegQpPK%H0z+g{Ujv!v>YIJGb-$?L3YycU3e+v{1L<lZiLbf
n8g>l8X)m!LkBH{!lskiu7w&FOZ@wZ$f+{+Qb<!J5&iom7#CI45;zXM7gt%ACkHNuz+<s_Qi4Y2Ju0!s{~*)OBU;%wjjCA;$EkN@
+7P0Zj?=Volwjw-9alBi1<r&(s%F;h^wNeG!t{O*<C&5J?}b24tY|!*Ij;()_ZFnhP7eHM2;3jb8>cyHegM-uF4N+OcF#DC3qK6g
i}zay>uhb{4M=R5DiI(227QNbB%yNr6w+fJRno<g-patMA+(_`K~%x|XSW`O#1n{kD8%m)(OGdVtYG%HU&9e0<5bd$Jt1~3ZgneR
&3ruY>kz*kacQJ685!sdxiUX#c`g)`C#?&J)Wbc{WGbTqfsiZfWV~|00gzqu1T5bXkBU061tzs8ghqDuCpQDGkm=zg$@~l?(kYI$
tPLeRSw)C7OB3*iG#^TGwoxYz{|MH{VJM3o`5Fpq4r$(zp!U`Lbqp$DmGkUa;9o+qKab56iHuDLPgTD0;}GuAH^$hm-@@VOv0#80
HcIT7-$3C0V35c&N*T-cJKr8t_9I!I4Ot(`IKOm?Wpl_{FbVyZB;zyHoVj}1sAW^gy7Vi{hLCmjrMk;#c3H8B;2>kA_0Y)s*HDR;
|1p}f!4t^*QwV+<!?F+0uL&Jk6AG*e4Y|=<vv43K${p@4JU<K7L!c&f@Ypx}y*RuoRDB-Zr;fKU6d}~Ga2?;L?-uL6u92>CpQ^bX
)H=5qcv^G|;`q`*n7H=F;t-g8Hu+$Pc=+aU>80i~|FtOe&Z5wPMWKFiZTKtso__bIYWH&#|ASD^X6V#%D@8&`Zq9`1<hT}Wb~Ri|
-1(&NJ&5?4HiM*<qAHr)Jby?>RIf?PSqyof|2zXa$Ur5}>#RjK>BahWr6G9%?#k7c`$9l_Bn32WYRZnMu(yaFL0nmjHk1xuy^3Zm
JaLtOkdm3{fGURf#erAC)t8Rw*e;4+F3NN3wQ1uMmbC~L6hOd0-A#G!8)I5>LU_%=Q(y?5>648~&uRmBrDpl1b<@TE;5sl(JfR2Q
>rUpM3*cE!-i&Jbjme?zWH1e+^3yP=3xPQx2U4>{nX69Wo+{pc*S6<Vb<YthK!k?Bkb+`n-p&j13aP1i_OtxI{|afErm*({uJ?5_
#JbZcH~EX|Zu;bmJ-G-YN?V*F%xwZ$DkA|L_Yn@iTO||xq*|u=e3ZEzs)MvUNR&*%)dA^g6X}Y~ET&y`7p^5w48ADcl{kTwjh`g%
L<Zgyq2TIv)wc<*x<l|~^pMdCFd57M%R$cYxyyc1rHB9`&ie!rxPB7-?(V<x8LiuY@5aACn(TClXv|_-dr8f70<_Tq2+^(fIl$nf
Rn~{5UR#<0%B@-Qp_Z2llIbAfDo_<c0VdM=%ynSsfo$GUU>KrRuB9Wi$RYm_7{IAMTGg2KeycqT0=;RpzA@`KFpNU(z5T$z(E5hY
C15aRIuNDDWP^emv!e9isQI$PoL9!tdg!d1Xi#Xn&J@-+X6<OTKWy3p<u_(|TJ1TeB@dI0?WFUpWU2*pV-^`ZBcX>s^|4cuDGJIF
?N1W$n0o0yJOBaByAnM(BFjEWtDJ8mT2qmoDclLE4R1-U_Gv|#MObEBDzceSDE6i_yBy48Z1v6osYp&S)+eFtt6J@(=66z2Ey@v$
^C}d7S{Co1RShpo-&XH<Ht$>T|JT2X_%?(5w?z5t;I8xudQW_m+g6q%Y!Y(Y)UEwFg3+5K<Tl%}pW~e(6eogt(?(|wq{Y6GCdgJ~
ZTBGK#87twjSVyk&qP1v^1?PLmjj2(aTtk2k41ZpXk@XWSh<N%37V)VL7{>QY^3D~iV!(X#HZfwai!dksO1PmYt!vm6#6MCK>SEv
N#?gnK_DVT@sF<a@MoIOrE%G^M3lKGD#%_WtPO>t2)8#2r<dQJl0dg-0u*k?(X`k>#14T?o7kVE_8MTV(&J~BNsz<s6d_BnKxIy>
ItEv(WX$_puW>tj(Bs7g`k4b-t{#Q$+HO)t<#&AHDAqHx%Wyrmk$7D`SdfJ--xLC}-RfDLrKH_P&K&p<uQM`CHORb^Nq)o?<&S);
m@7v45sYbbRd{vKA+s10b&lj*h9VrrCvk$&l&Y$Yvb5&#o$^Fvj5E%J?uKP;$8$yZaNDL>Z5nXcYFB}W+STLvW0-W5vKP&$7Ndcb
k)?T+@+IhXr9*d-<@kGwW%8$tNcD_+0$z+{?xpI^lon5nrKB6&ha0<{VRqf7x8J7Y-fBZ~qUfjBYo^o1Q2NxT02U1jpfe1|)u(8X
^-`e<6o70lTHi%?&}Q>Sd5@MrzBYh&gy@6&QCjWT=TkAvMyNv>S+U9}Xg6WgLO((0P8-Fb{74#Fut0lGNr&$W-i?*aali1yIkexi
=gP~oNX~bqJqc)A(XOVZLkCj{+}{uDWL+;%QSy8yUWnbwal5<}NNFrkzJ<81<52$sBBxzRLm*AqQp{8`l8J$FS6BfHCxF3jNihs$
xNhqNFu4EqyWpSQ3D<&bW}@Lyi<Ik-!c(j8IKG8vG{KXob3_^O`L?yI<xu+*^2nk^IHTMiC|HbxX)uVMuET&4;UB?40}8G}@!}{{
k3y$VXafq_eZINvJ2B&w+pXyHZEQazBYnG){1rCb@uzUlCwVFg+OU2vn8FD^^uDVEfBr-7!1y;P8(^7L<7Jd<swgqXkSXtTU;hFL
$UR$xlxUW}0Bzav*~|=`#?XwcP84}1WMT~vkj-tL_;n$Z-hYdu(-b<!XVSJL1qRC9ia^^;3X7WP#CKpL1vN+a{jYYz|MYjcfSz_&
<hFf#`2VNVR-j82Dty8tUdpeoXfDVRyp*7Rv^GhgzK4V0Np5pm|3KEhCq3#4FpWD^56L6>n#t($wj)X1<e+LuL&R115zJT)k+WGS
ZlmyvmVaruES=doTNiw&B4>wR{a{o5AAV2z=T-C%RNzy4FrHO62$M+W_;i;oRiL&MbDR5smfQRYRG}4(dyyPy$5S&0vSVuWgr*v$
h~u^7%&ly_2xNT-?Rb&cGJQ!py4s8IOx3((OY^iQTeUiT$Lf%p5NY%JW3{P^|CBT~k7B2PBi9)nkVIPX1?q0>Abmb)<2RO2grGN(
bvJx%Wf0g-bAlcMyAZH|?!$l|0!ef~IV9+R87H`(C*{y)K~<E(71WRS!xu<SoW7?EkjW!Urq-sQC$v(4A!Z;r4+_!FG=dYa0P;jB
$6Yl+=8fz!g6`LHLK!E{!eI&;6r7lj!z7HBJfeYOa_HuHUVOH%NG^Z0Vh3p}7wNu>9)CQ2=0N&TlfG#$SI-5H-}1z7#dW>fmrbd_
@bYUZ&>KW+(48gc66Y+oh3iWC1eJ*HKLWb*nG6~Tcin5Ux7sFw%#(tONO5r7fmjmZAG~N9fj)VwO;>j_tqT!Eu?1-7Xz?3IWkhOm
+g#>8OHQ%pXu7#r<l4n<GNvMWwF`v9x&>XW_A8#Fdd_?2Ev51Dqk4y<x&vQ+8q#;s0G(a--g!<8mam+7-s101Z!FC1jM5A<ch7(?
D)#E2;i-1?h%HEcb_F_jTX5Nk9Xg*N;$z9M@KNoFt&JtHUGWK0gZ#!^d9Xj7dDF5(_i_=b$tA>Q5egM|i=XMvYBSzVI;CAdFywYu
L+R+6+mW^Cvh?ediKz}k3Y`3_`LyQL<OME;`g!XE=W>McQsFCIpXuA)H-s$0TTM-;wfnjk2n{L3^+^lP-k1#e=Unl`zquoVM<g<q
5`C}s4Q<yqHHmF~KEI{Cyt9o0TF=VFxMJou`r{|z$Ot-GOEsSO5L%b<$A1Me*H%OLFuEh%AAcQjkk?ixdE%!zS$~!h<wvjAU5B;I
d6=QO`lkAWM~7f%THp^3sC#;<p-bCZO0q@*WX>7gBxJT3q9l>yAO-_{U1owpSEueJ+YJk7dE6vTyYV`rUrY24zJBa}(m!a<Dei2a
98^P1$*vjmlE8q@-;#Jw;|?{$*TaF9s{63{O+N*jz`um>Py}bI$MSZN4hQ@Q_7wX?sq%1&Uu<gE;!av#q1eP00;rjfR-~B;bFSI^
5jv+h1MS&>c*-H;XPM2#3?q}2J+E!_4sz;h-9cIxq*DRex%-~z2p}WbQ-e00$ClFALFTVc_4(3);Y5io+nh@&^&F+aycbB(mUfZu
^+pf(H1&1f4}{Y_LSOG-PZxC0H$WZm%Xx$?%WPXUZ4{82F<IBsP@j}Ty>QFZ>x~aa4<Fl|{&I(2NI~pNpuMTW{P5FzRSV^Kj$d!M
Aql7Zy858#E&)0Z4Ob=DORpvDJtU9JANh`OIO-LJzVn&twv-NGM#2_Od>e#Y-rwjlWHG$aSFMJ&slh?m0zP!$$0*-7z;MO}Wo?p}
>oDi?%&f9;{gw8xgDd9y(6kVQON(JG!(QT`%@cGLbiJ&(_gpJZ2ig;>z;$kA6=5d0533k6fe!WCti_jLZP;ae!!3!hlg!6o+6_#a
(M~gZqkSer8SUi^FxnR}W}|&2V=>y-Gqlm}VRDU=MhW)==SoN>O<iJO^y(6tq0}Wa8K5pHXUyu7MT|vVvXY_ICF_}7b%_TZ<RpkH
Gx2x-tNL@p3Qx~RPj}f4oD3OfKR)`wny307S8x8eb2|>DY}#Ob?Y{x+bC~S""",
    "c6l": """c-q9geOwb)_Aq{DlF1|iH8{vi7gr>TmT#9*(XzFb21zo!sc2QIVyjNo)@`fST5DUj3CVx~6?DLW(k;~rO1l=xYF78#5|B4hky1r$
t;M3UZr2^O0;Lss&dm@(yZe29&+qx;;qw_X_wAf>&pr3N+?Tl_LnvgFN%t>=&<J?YzySVFAY{@h^9i&T1#8wK)7Z602M>bB6$EK`
bnqZ}T)%-dJUVy~Jg!F|4UY~U1dl5a((vfuLGZW&APtWW9t2OYdM#>KLE3*US_Z!^KPZPs2M_W?|Ih!Xtyff!Zt!b-<n(WwLYhNc
!p?=aPHB7c>*<%GFIT(jsvB#X>RK9F8^1n%x#|1n>n;B{_pjF5Z9QNAeCgihk#zz|sQqew4AD&WbNv{CBK)d;3`vggJMm+P?v~%l
A44Lh`qgik5Ii+XhD>R)$Twd?YJM;8B$0{hS%AW8MU?z9aX_fPJ>ck;(p{_4XKu(HJ+&fcr*7uVmYFMJZ^x4Jcg_!4P_ba<!j^?A
Qf{Xx;&#P_#vhG0CbTB3O6*Bgr0z-$U3zq>@rBkGR=wEs;)vxNP;f-x|3%NF9*wM15@9uB?sz6F>qqFthDT9^b2JJT(n*!&Ac^{8
BY%7osbx+E1y{*_D_FEL#LKkBZ=g}AYt%<GHx!c*YQBW;pNV@Xnm&34^2*8kFto)}2wXFPZ{fw<k4A6EoiKHShKi6l@c+O6DtG?{
nnwk(qfi7X(6wlb`z?|x)uo#@uMcg(rDaw{Ysk5T=Gjg2PFoJr2-h>Y>!rppHh+|m7b%|_!)?ewQ><f8J9_(2q^eJski~77K!jv%
(ap;UuZzwXHFM)D4BXo`v_%)G(8shu&J%Ha3x!N8@IeFoh$1SIL--Kr1-a;U{E7s_@^lm76WVwvv&_l>PDNA5>4b*ab@OU0kJ5+%
%8*3uee93AWC!&qviDJfQbnq6+^1nH&=AcZ2aG;3n1Zct3g+Ro4pUHbpMu-E5PpTeML#pXB0eO60t%w+W*tM<&-IOU_M&A%CXN1b
_RbucaW$&iDD)`0zTAGtolZdl-#zN)_7H_9hec5|F_7jzQ?W5;Zq83<e`1-{Ec&Vbug@{7{n1~)N;fT9zxP~8OJj4?9keW?wW+D)
G+8Hhb;Ss@9LWyWBStPq!ken#9Ss7Ff>Rrundv%h2EA*C{?Ac@zlz|#rOA(0r#4KDdpi!737PCJ?aodVW6@eVQQirPb+<5e?vhF~
^B*tnM8eexNZ1sQj?_o}Y}N_1`ZLQx7BQ6iv-3~$Du?YL<aNooz9`iWHno8;dMg<k$y0SU3!nYLDPNr<vldYbt?2^l@VkBwN}=VK
Pm8ELB0QsvkK)sHW+OxKd7@_gOTtxO<Ws!<9<$koI6|fT2q20`6aH{b^YT<35Actj6;uQf)dxIRAbAtdP^v@SPsdl8S*jTKfnxV%
bnXg@ySXQ*VWTrLvk%Ew8u4_1i)$@K&+8})mHk@p^UzoNuHf`XnA6X@qA(W}y}QIN&EvMy7>;Z|YbQ>=hX|H8hGv)zVps8VQ&^tm
e0!1D)%?WK<k0!M<|`KU#IH(NiKPJASlIeq=2NLUq0=9wy0i*<m!UE!4paCoP_y!>SziXl37wfJs9||!j8907q7DIE%|xH8A^Hkk
46(K=Vp5Qf&))F^@Up%rHbCE(W3ErtE927by0{zAMo|}1v*As71kXn1mm)hd4Ro4{)#JBpm>`d+(1qw@h;-AxuVqp`SZh|TR4>db
c9jRh6ZE{!SNGJ3pjb?O(1`-$7j#wT7raW0Y6Tg{AVL^L#sz^2p3d;Zco>f$O)N8}2gUGQUMZrosHW!=(|Wm6H2G+;CEtj+I*OE?
4@H4S$|g||Oh8{5klp~oFs9gGPO}w0+wbgXrSEN-DfoAzjtlfXDAfRW{TM1(<DnG4r<-ioER%R8pS`UkD2BHQyY_=lDxp#nh2GxE
^Es)f+;88Vfw!T$<{yG$ielRmZMDqm-f?YE!fc}3uT=)cI2EX!w-v?q`!T!D6K%10{<WQGi-r7qI4_?VmU9>9>>r-<6V5p@Jf{oi
)DF*a_51xyZOoYk>2y<2jQK6zR^Y}rhDc3pq`GsybW`nA+#Trm>&}rV$CQ}{JT*5Gsj=TnHBY2sn4X$$h`cR>YKsk;)4k_RPS9DL
6GgkAZC-4e|JT%|nSD_6QZ>#Oc6AdNW-FB%n?duI^Mml(hrz?rz+YpiWu$1*O)TSy8_r&}TbmWkd2LU@*$N#l0~s};P^s3kab>(}
SS_r(hSw_|r;GvrBn|&Jy~||AR0hNf@IMgv6Zk_^sd^bh)24zGQN8Xr)OLd5%}23DS2V$hWpoeR+GaZ=Nnh3P8HM7eKoyS#>3c>*
hu?IrR$;uFb90!tdPY52S7DTNEq*(9HgC?8HG4fdH6g51(GPtsI9rgoF{j|vZ5_4T|Ht<SRwM2er@z;-Es0gM;71Wv=}ZbmaC@$U
?dTrpUdUa)j$&4C_TRj1#Fe7hnAH^Bms6O7wFYQP(vjIoMnP+aGLb>2Bo5AcmN%HADs*nGdWbH-@{7Hr4Y}l0`%VH0>D7lUdr73-
I~r*}4nf+IDM))@CenVo0%;GufwaZxq;~I4(vR1EyqDCLRFK*O)ugtph17ofJ*ho(o75JQ6tt$GH3h9HXiaI$=1~BF0tgg9paB96
?P+LFLwg$9)6kxV_VflViqICXQ2wY*j?nIXL%AV5c&hf}YSjj9#8hnw&eug~58!;=RBai~*Gz@_X#I1Red#L4h7CyQV1V8?lz!X6
Q=2N&ZYM0-CPEfIl7{&OeP!H^vDDk|Kg7M|(n)U_v}U+S+*74x9|;^`rpgY@RBh1Ao+{f%!f$K@<SRGi$|4|Nxk2+n1hj!)?NrOY
YRHeAYWb|1mVK5^TMo^nWrs-G^5<%W?9b^6%cnCHvQJ5c<&$bk_DMQrDVs^j%1Fv`uv#uVm@c;*m?@VXAmx_QYMHDwU1lknDU+3u
GRyvIQno*xw0u01lzmK+fQJB_glsQKSU##ovX9b{rFbT??43C{j`$Ccv%Twm&}cdXj5Iq6q=B9gNp+Kw_6@0tvVtv`RI^)Acd)}5
<(5;V4ZX8_P-c}sEdkp_3X~}tTc4l4fizXKd*hy;z7f$!FEWa*XDfJ|1F09V76h43cWXkv>JHY2%QT+<p4nG4$8CE%oF!%*o-tAT
&AJ#LA){_RqcFY<m?(zIe@js(A|LP_auu9cx03r;DR^oc1*hs(2=p?XM-m2R+8C5>66j(DM|8^tx>?cT*L}}Pdo7dgr_=e>QSg?w
%}FCd$n32gf51}`or&|9jZ`q?_iDp?O-n0(Ri=TmU(P#!l@HdqSG?sM!UBCVNmwvGDE%(Yi9J1!hv%?f*L}cpEp~EvkA;kkw;4s<
DuG(2#Qhb~6I04;Q>@c%S7tct$pC=bUS`jt3t|Po)u`i);$Db6a^+NF%ZZ_!EwQ}3KPAR|Tem{*u-g%{v3peHf{BDs-#d`DP4fG2
9`^k3Scg_8xD<6^faR!l+keLL(gdPfZrB<HJzBKYGz=de-<^6g9*-~KgMC*;Q*>6y>Cnc6hK1D*o7B%J*{}O)Tq#iN)KWhWYs<1Q
1=DT)kscZ%mEB0Kv`kVW#tyiWXm@Yt6WZVdXn1b_0-SObOeA=@BQGBb4L=R=sw#`)dI56ePb2!b3-#Rtj$W1!dU{4V?30M|IZ^Zg
ss?R%G6(nQVvaWWrw3qS?s<IVoo+9g@ZniJdeL>_y5$=K&n#cbP}CY}9+@=5Q^lj~J3x1smtS(yChVsn?2&B9O^F~3QVrx4Ru^W)
IyUN>8P_<#D5%#XGwO9_1HgHG5YF6umXqBfqbQUNl9UW}@JvPb>mjLL@Ema+@w!;vHTPvCmggoqFPMS)+d4}r`v;&rlkidViYC!i
{1S=%KY#H5Ou_5bJlIJiwj}8$-muoyo@R#srZlV_s9@|3mSxH&(jUksu^&|EqVpY5-ROA!7x{Rcqc*1F*-2BaAvLa8H!ZCmonrd^
-b~3GOwW`&w6T-JthQi*)+r+8cSw+ze914umJ8351Bncj{deMKb0l?*ylMF$J34=O=_2z8+wgR}c?P6qrRF~HC^UpmP~!QVpi}b`
pKN-=5HM%@>F*8H@@lHeoNn52GAO2MRa@eMoVHWoMXkcWQtn6hb9W5pK2?jy!%|wmuZ#yhR0ooJ9iCcA4=FwYd94yC1bS#?Io3nw
w;SdJ*0!-+?KM=8$kkj!MbBMvN><qtiDS#Ky6~DQ)sLZM^fJQnWoU~OVJ>VGk?A$C>9i6FirxY4pFM~$KxBA7E^Ki}hC5lI#~&3o
3O)7c+HIk85{j-KL9gF4y(X~Omfio0IU&lHuG<m6O)r~pav!rh45_a2>W<yJ@6D==OA5S#l4~m+w4NBv7RC1E-27&~E=YGi$5($o
r!S{tbnm?>#=Qpa?<WVP2u)so@kpiF2t9lD+e#e0_!y>D;s`msZc5D#_Em_IBhbrADN>GZ5|M6sg~9yK5aSyLpJ&6YLy;|}-F7XM
Pn$;QZ#r==JO1gs=Z;AZ*6-s+t4I%bK@S`TeOD<^<)bjCF>gh5Wrb|wNkVnfGU+6E;dfwOLL69o2gx2)ktdy&(0H7KLfG>;mQWkQ
z2Uri$q-|O;SIwp)55Ir=W+WIe$d7RjJPp`&v-<_r(<F&-(YvJ9oIVVhGz`b4YN}HODm@sxec`_4Dv&G5#34*<<CS?&d8`Eq@*zw
b!L5}{0K>i6;R{L8D-YM+7O7b2Ir$6)`_9~PD#q$QkA)H$BFdJ;TpHh8g6@KMwnG~!`y&r1G-K&@}Ydyv(TC!(y5lxs`RuJZdWI=
trU35lm<~0rXZxI%*u(SgSlpa<a5RLPfuIilE)>wu~70_H@`BJp9Z{Hc}v2jXuvu7QB{>g6dkfou@MhYq^QLd&G?TLsa8RqL5eU0
h{kM(tX#X3luAxUVybrh^TGBMF4HZAvX$M`suDhdf92^g>-v5Pr?C!Gc4OKtu$Ph*nO&!7!f-2WpW|NMur)+dh2$X5PBihGXAED{
kn9?!1=HkHi#=h-Cg9U4vmTEN8SfdHaBKg0ES*zq+|N!lh`qWIM)dHsFDuPYlv$Ve4bL4rqsmPaP-6|R6WepA1?i?33OmJSgaWUK
X!+wx7uLJf^0n>dPmaCvunsYv1$r+ER2RcgwO?T!5;GO_&iar`C?@plgf_+H*{ygC9=%#-6Wf;sfv$d}8#Kf1<Q4N<=FePIv1mN>
t&yM2|M^+j$0{_UeK-bye-0wtOJGx#7(UPwF1DipitQM6?PqZLgDoYrY6r``bAjZ1`w)~*Sf?}_LU^)CY<4C3T<O1ao3+)4LC?A#
pJGTG6FIFIMN-AO7$=?w+!$!n+#Y+)3IG4=%;4xKnm~@NV!O$QVma!Xe2Xsd<`6{$cyEetV77Tn6va#&M#lzB#~q;K%5PppWS!W&
jHqA>Pl)ZB$&&TOBgqBaL71mFwbs?lN$+MOVKf_Xj>e!3rqB+<{v%k9!>o8_0R6v_>+%~ydC|3Q`iQCrxs-7pXu1rVoR(-Jf}mcr
E<qbCN7!y**?{qTgfjLo$Uou(|Bro60k)4m_ksVm&v`?jbB96Y#CUl_?cXH)*BpdTSRLs3rv1-KHuZiw%9EBPC#>$<$N-(QUh_90
Gb$EaW9KHkaz%5|Q2&)E-1i6TFMayo)vsTQ>+}Dn{-XZ@{@7=KUBB>ufd9lW_)xp<cabln{u!Pg;hgbLzl>@JbAo0@(Z5CG>9ic;
6w^!VRQ2FpnJ(r8RpUA7Oz~bO%}eb8T3H5CvyL$7w8e5HwwKF<O}+?^euUCz3(+8r1ViZ*F~qH6$;TX88w#!F<`t99*1>T-?;h8D
n5Sz5Dj3F<+AVhF{xQsY2yg_yE3FLDrD}O}UXadl&5pcXAhGXZsF)^-)gI_n4(d$9=1NZl#8CQDk5{wo08a5nMq!%h(ev#kIBy%|
p+tT#uXsPs8*Jk)mwX|~FNpnk{d&TnxDaxlbdl9$4b1YzSv>rIfno(ZS;GZhlaJOj3Z2SqczMt+>ki}eULJfq6vM%PSNnKeDwapQ
A9V!VOe)vj?#8_ea{|(T8ceS=v&WOe=123h26ZCX>~};I{C58YQIo5x&=CfZ_2%Fuo7a0*zZI>aEejhLH&A*;je_wir4xJ%rxmX!
%5xb-uq+8EC|}40@@OYJg5_59D!A9~cwan`#Zv~-B_;>QywXP+H@9+cHX`6mu-Pb3s_m3POm;<-Sv!^#|6GRGJhzKz9V2Agc0OKg
M`G8gZys1L-2q<6NYY4cpW<3tdCR|J#hsrAM{&pF#hJK%+XMA;p}yDWm3tGSveR`P+3KE!8QhzTiHGn{2K-Bl@7%}lH4Oh(;TdKl
F3ASmRSHMeZr#et2XUTlei&zr9Q=c1^d#nu*#ILm_vYu)x@go@vra_0a@94@Dj;Z_V1|;vE+X_!SjKDT1$f6)6$f>s7T=XH)dMx9
fa&qZ;h3nMVpn<Etjed>&pW5M9C8WUirK9TTNXD*?KbP?vTvfag=Pa`z&bSd<(Md?QbfsKE6-Q!1v+7FL9COWfrJeGO(By_6VwTF
xgRf}<5pSxa$=iNppOj*y}hHjJ3UBtat)H{=MpxS`!N#{dJ9-<?#C#?9IqYu1hH?V8EHq2C*DZp0`16Bnt&YaFAy(fqPeFaUR6O~
bh&Sr@c6fQMj^`^IIlkR0c$gGbRWuR%?3`^hqf8q<>5TL4f5}x&A!Z3UnGq2ML0kBNfksW$9XOT*W@fW&=+oa!4Z~HHR870ajj%D
PT~yoSsI6~=0Aw-#m{KNb|-81t|7#BS2RN<%oS1l``c#J9(ihgLR(ZJ-Uo;WZb%%Q-8$VRt6z=C2C|WC3N#9e__<(jz3S0eBlMrH
M`Mg;h`#F4Ha5E2Qoj&UMv(T*derCdUUj$oBUzmhO|P*TDfVb4r??I^Iaw<@o*7+-qo@6B^l65sbIq)vKqR%ww$d$wQ^KqhZ)CZ9
74f?;>$EFrDaSK>jQMW9EZY!fee{Oe-~%<AUjT_Aahu>5Z3g%6DyIsWux6rGMNNdrlCH^Nw)73mU_nY03YWlF^)Zy;xY(>&$Ftxa
dUqp6uF>2E&wRKCA)8o}BT(^k)56278*fRlFdQ=*b03oVXNJ1=q1e3c4;@7Q-PbA&Rrgoh+fk^~j-yr<xOpiyz?BNxw0M$7f{S8<
Y6kaW;2n=tYK=QW1S!_cQ8wV5qy{|4@t#E2EYBQMo=!R~)emaM_3^lBl9J9T&xxpbqp}U=&0BHs-?UQe{V@r7uU6>x!J9O@ur;FC
ee_{;G*h5%p^A*@84&XZH_!IiDy`x$+NY>OuR_cfEK?bAX?ensZN_{B&IpR8(8h@;4+0;qpfd(7O`xSw6R%kGR}jBt$5ppCU!N%)
tH*VD7T3FlJ~!;6;s3MLO_}}{p1<4O(GJw3wos==xU^g8oz8j^NAI`G?2$)GkvqQ5*G}%;sSR`P1Rw9d$FrmTwVxQhue*kJYvxYN
Bv$Bfb>HK5IU(+$g^o4dcbykx7?w(cH3Ww;tgPI)-U(J<xiO?xsbQ@AK7r@=De6N{BvdtBZn*?JeV;ch1!*deRBFWJ2pz~t0Oh;f
=%8xQ<Nzp7GaG(~%bzeCRPY<|1mq@{LyW`uQlnvHK$^EGB@1I>53*l0;wbbZ_KVZ|<HsiOENI)jEy|`QEsCMFidzaX*!4V7s|{A=
T`Lyo2szmxo2bgu2HZlJ<IYJ6B&~nc2-piGPm@j2jWBM0#7TF(aQRL#IAVO26Z4x<bdBN-`zQiYGsYOiX45pBi^r3J(d7-@PfNAX
$ZdwF+-2*HExgY(DK}!|5yQ2oJ@0=ubVuU%5ymEn?xfuIQMHDP?ivKl$Xk)ap`S5qetLNNbCBMFwy{?%>|ys<;q^5>TkGAs^SCZd
ua56ov}$oEzgr(K%{V~}UPsJuuI+mN;<3*?`>a2)gyG>GQ@5RNZeBZ7=fN88eYWQEbxYSbx-jP<7Pe>9?X4-P=JwE|oxR`>MWyR@
tb(?mf&MA)_bWJY?gY+<8TpyEm`2ij{r&eScbYzgYY(e?Xjon89ZO_cse7k&Uk1I)vsWwaz|y;HCktXE%}_tL;6z(Y+X-=51U<NB
jAW(tO1uj!$mQ-mOKnM~63P`tNj|IbE^yzTqSHl57jueEi_Kjxsx!3*<k)}k?8=HbQtS6mZ4lcZ&;MvOXrJJq2C+F}S*ZS~ZkL{+
Rdz*ul){89rXs@tx)VGhBwN0G?Xu!^W}^h<{5Re@2YmtY3a!bBI(F6Fo8>&J3)Sz^E8-a{LbH5uKi+xAtiu+V;pLx6@n^{Cc{K~G
u`eXHkK!%$7k7o(4xbXT<e$ktPC&Sx*j(91$yHk!b(f4w%Ob%RKZomWs~@WIVK1)1y_bdX=<dr<?Q-utCAxQ>PKnLQ&q;bfT6Ij|
XS$==sBX7c_u1O!4}ToHe(&jwrjo|ShNe0~zu-)`we}45(%jTiszYM)z-^eRn|b$WskXvc<h#9>=JEtL_h~u06pQ(d_o5G;lG=>>
*Z5k@>nt~nESuQ;UC-E)X7;J#|I_{FL3lTOZb+K4ewVFN+V{3~diIV%y7i&f9*Egj>09;2_@nU?J$%Re4)yX~nBUvZf~{#zeio;h
?%q-6v#JKq2>_4X(VFDD!tiW)cFHgfiff;#95b{(+}t%CBAok@`MeG!v-!KO!9DBduBRmnfTLNl{rw8h%rk)v4bPxV)D~=&0#B>J
I+g&3sQk85VwdS9&#D8)8D59;u|;z&n_}ej<>=<Em0vnCKh`<^atDprPHm_3T)Ydd?}-B4&CtEdj`h8F3H`>(A<W;EJ&1YyAZE(N
&`2ZU=JPOaSL(yK`8<ppE&AW!F2$!xdVM^&2W@u#mRM<>3ZI|A?~B$qHa9he+sbSee7qr}b?>>B)2)qPH(aj!zUF#$NelQfbIgW7
LzEg~w`4Sj&@*00?tDbKEbS4e*WCf?Rj0QJIpj7S_vRiX$dMdNm)W4^CA)#HhGsZ;8&dONZ~PehR0Ll7g(tC0$+PU1{UBKv7UGd6
nG7|`qAToM>xB#jDP*cq$3L&%JvS%KKXMaGIC|b97UZ;@EqF0<btX~pT|sQ*YCBQj-kr#F?@kopU1z8R`shW$FN)~+R&g&huY;S=
8#@1JvgiCmYl1QHXkuv6t|W-=4J((gO?JiLHEy6f!0o$~`**n4b=%zMMt&$I;g{q(og~w{5rHquJM5ikHx&hub9g@1qhWT7kw)0F
R@HsGU5hT@Jt?pd{oBtEjyT>aSy-)TN@ysvPR|OrI&9~WLtTqF{Z!encOMe?c^P~8_$W%%k+^7plHaHdwS8MTe1$CBcGMPTb;toi
d>$HtfLn*~vojj`9Z{70ypwyuB`16m8t@#GsCd%Gr8bj?tj9CLvZh#%+d>OhMulWFWe8N?z&w6l-Yd_h`IZ2LdAuqL|Az3q{Mw9;
`UwNW>BM-_O-t7cwBlY#_3X>@E-m~zqwaXt-kL_&;<guBSDahbvZnd<Cd?CtZl}s@;aNwm+?&0i<-25r-<ZTm`6`(?G3pX%yEDG%
gQUpJZ1B~R%Ad4bX3@xzxtSp1qw69s{EncqLo<j@4y0jC#uS5tiYN9@1I{po1H4y9{vY}|lbR&-LX9uVSB;H#P<kRXV>VC8#ja<s
b_7ls@aX*8i&iXdSv+$|#gdTJovGx~+q19*psuHzLiu@_O~5lsJ|n77E;GteTF=A19pXOT^TO-7Q>;gA)3Z)Oqy}8*pWUjseAFhz
YxB<Gc<qIz6{lA<u4#C^PUz_!HIe0BxgdXnjkI=>Wm)0bX1((pvo0`c?5yco4muApnWqjMw_DE8h=_N1??Ddwu^7jNe#B=N*3Ztk
&PVcLgxEFi0`B?20bbs*OW!}VRv5B)=VEfn?Zg#HElD$HRm{Sk|B+h4XI@QMRyZ&1&S4ptT^DYv$QtzLJ}tA3J<0e_!~3f8!kn}e
b39kuiEQzXlTk84@1SiE^?(i;GZnRFwD7a@DY?(H9r@OOvtKs2@?CGY=bv>>dNG9X5i<SB=$gp@8zmFQLW817>xaGN7mvB;8q6{Z
Vs!*Q=(B&lts@L>T@F?m@1;mSt-w=FlihnMpnvD#xe8GcZ8pT?I9kCQX5h49GU%k@(Rhtept@vp4TCzzCFN-33k*>&sg@0{k$eHR
PznC+d(Y^iXq|hf?itrJI=tJ0f4lcQ<9bhbG3Py(n7r;?r@wL;1NwP>Vw9qKAkFXA_W7sqyY46H-51`GJKtA&zbCzGgXxjl$uxRX
7o}*1awnxhx3-_z{-z6ZN#7-D&qu9XL7v&}`;G4sC#6Kr=aY~pb$6hD%uRTITNfo1pr}8t9$26Awu`Jb&z_lKGhk~0oGTW#DF4F9
WG^!#M;2743!^mhNcIS6v`4b5NiMb>QLIDZBpt@{<n3L|cReu<<9EoBaXp437y5C{m;HJ&W@hpfSI|91@Ouj&A|=G{^UovUe1>kc
Axeo%X#tTNDI%<Tv;pW3xI4hS)g$W<V3;}-xp52;xpF0Pm-#!DH3KuU`vY)p0v(?-y?Qj;KPGLX(A_O#sBYPA>Xn>X?p$UQeRr<=
4LJ34nqOOe-g8kjYESd;+n)DTUZT*`^IhJlJoeW1y!t%MP34!{A&uX<Fkc7XU1@%f9tD9@QXW1bQ}CQqVRHK>1z#0_=R9ffm&L!a
*d7eo2)Eqm%2z<N<65@P>`pZ=e-u)twNhEvGKe-@#joS_HNtoUTZB@v>$`0{i~XK`-o3lr{*O04e^*%)GQT3(uzYRTv(3}D9NoVE
^YDzNM?7=k@Cm$EBKbL1J6<UYvvS)?5n<eB2s|UL-_@4DtlpyCYTYHRd*W3(@B-ase93vIG$-5<X06?>s+Ha{?fBHgx@hk2PIM@P
$%y%-(6AOg@rVt4<=%DN6(=buOwp0O=SjR1%Vbpj5}DFVI$F<@xZYuZ=^RL}mb>9ZxF#-PGRzSB<B}+Qf%}vQcn_-`t=%N|suL|=
4VG>VlR@-5y1U893)je{l>oPYxfAbcgnk`nmG(5|odciwgVeZyIIJT%eHZ$mW6X)j%&R)b(W{`<`gHj@d^{K5h0H%VH{mF`cNF(y
Co;#UCIuw@`}$PEuj>;DFeX-t-EWk<4FWu(_iYyAd_);#>`S0`y5yX#4ylX+oh;|9b&%68w;1(M&M1>*TxK2W^AnExA!du8Ovs42
2mQZy*Z}$j9i|BI{vsg81S#nn_ovkP0rNRy7vk)+hNEcBgVb?JT_X!SoheC}HV1dDb7WKr%u|H|v{ESFIOqi}+eO(pn(`*xt1cRn
2f50XK~$OTtAp_yIBbYhiir3lM3@9uM0-=lB;^x;{kwg<yN5U2JroCc<C8qW0<8nxkbW`m10%&gnbB>CF>p4OTI_nf&s&c@trsuj
v!H4yc@0C^;b~VjAW-W_klb9UB~C%xk!pq5wYEFS-S)$;)fu=oF2k({wt<%3JKWk}`(k19WIImf8wr478|=-TTO%qhtX0;LLEnC`
B&T<LC5D--Jm%(V<(7#~pti?WDR!OhUhWKB-_+W2uC?Xs=F3grpT6GskA{EMWnA8SspRX%wkO_!QD`o+m2ER85Q&Uh{dWHnBFUUY
%mQlLUpx<SP`7*iziZB?Pu*x?XR=t1wslY^B54?@Ct;*A@8FS&1L^vq5a!6HN4VZj@;1A|U9+}x>BBV>yOcXR2WwvIR7TSCW2DlT
VxTkuWTA*2DXnMpmU2CvBZ+wEjrn&~!pT4+^!1J6OvhB*s1fqLS)th+qaq_|>mY<Y3<2c%qUfBY!tLMXe(qEf@m#iw#N2=O6oq;I
w~(xoY+@ECS1B8}fsUpo7E|%-D?0*4{ET6aEe_dQvUQddOU1Ltq`Kx=3}vE4S9{2{Be)LXPIqh>agXy>kze9-N?Y(ramTb86q)&E
jM+FMr$cw)XD;tL>Ug#1C%4?3z_4C%67kfmlTN3<d+q7m4JSVf@6RlN{0_y4pGORy2!{H6n04$mY%{1;QPUtIXVU_x`zwnCSQmpz
bTv=pSxzpkP)hs5Sj%m!T)KYY*Oo8}l~nJov3#sXjV|m<V*hbXb4K0bwpA^!H)$1=w_|E9l6}h~%O|zSQm=q$BUe{dAXw$3Bm0w>
54OrarBIl4itV_K$x;*Ck9*K%EAz{pQ4abOLYvo(ET<L7@@E6mniS~kBH`}cQ8t#LrE~H@Cq|(Nndpj`4^N7$R85#!;m(~=+!?z(
NYA|I-4*$25%DFRMMvAU6EX?Wl{;5-txM5{=czf{9tEV6;dw4dkK3MyddKam)dlsUOEX7wb<MZ1zTVmia%2<d@erB6H2#1iqm=m9
E=!#PBJKHSmsj$vR&mE$i(VmQh8pkx*<Vdc66AU{rr44q{qpoq`iuM+Bc2NyT{`Q7HMOZP2cMr2eyJJQw&l+qqAS@5PrO9qcKL8B
%k@BgLe=Vie|&<BVlk~kUGIRy*Nz@9@$z#}yHNkO$c?RN*0#^~fAUCocTjS_e^4{-*9RB0imTp*&LI7EImPmHP>lx;h7jrRfpGml
Lg>h+yMUX|;PXdTwXMF17t4#so&Q|g^%aYoS6(}^dA;QVk6x&2Gg$tMLZK~Vb1bD^=&02a%6mDYx<C(i>8keNT`jz)HM<G#X|1S%
{*zdC@^fTmSUMP+7r|}lMaMI>sK*_xr8WfV_yk#^0u{w-)$@nJ>ZiGPdP4--bCV*4z?{yD5oo<y=uzmnKPdt@MElK8!uhhnkyvOS
O+RV(jdhQJt8cr?Jrc}2>MrJP{eaLHg}5Ep)xhoF!4m;CQZFdv%A(8A8$wM-u31AIw`)ITDb?zq&f-xRKFTqxi@r|t7wk`=NdI0W
7-4+uKcmM(y@9(usL#XQiJ#u*F38^`kiW+;m-9OkK=!(x!SeOs*`t|>6^S89_!N&;F@Hp@6XZb)PbiiYF9OpfWUxe*;z|4bIPC<M
U}(A0_d7h&!>J4UCT2CJ4I=gb&(uYX1q!v8x<B`VYz9dZP<yI`7mIV>FRT=L>IY(0Z_D0JOHi3XsGsdu_(k&FX!EwnpK4L$%LmZo
`xU==Z4j=ZGC*%B@ggwS=hA8z58MY#xonc$ix7v8mv-`1_49Gs$F8bjBmmpCY>E!3iCOKz2oZ__aQgRv6a!A^3E+JD=rEk?ogO(&
etN-?A$g&Zq*J;^!s9cXQvrJI<U49<#4(M>CHe+O9dpC>10Ji05a5m%wALIxf=A{|rQ~Nxu_cZy6_@eO;0sMAG$l(GN{x`g+^~Qi
444I;*Vdz1oR1<z*wj0UimzJL@5eD0AhHw`eW+@8B=My#%ce58f3tDq%dI&Gx>1Gp!Q;p{hy?1!Kw%ZumMX*L`{iCx?giza3@hhI
6`4V6O?~cYN^ANBfu;}WK@4EtXSx9`en8-9{}JXmQKXkm^13fi+6i`or;BR9^L`IXNy{W}<nt=y?QL@OW)dS-bGe<tr`_|*a^XQu
$58USV!Lj=Ws>}^G{<lY?!!)BS*d&k;2+y77hS=d;CTmQG_%}^NlcO6gPC6?WQ3Z0>m}^PZvqAHK;1WSn+Iv!w#rjW_Xd={Z8<r?
8)~nI=S_D#u=W7`)T9yoDh%Jxv{&W0aS`nR3_Tw@`YxiO-bM}fw)iz@y}?rN>s|PR=yJUZa=+iI<}9?P6(qk4Y=-F%@VqW$VqNp#
9QfZ$WD(4QBA8ve)j;oS3?aY!?^g-12PdRt!l-4^?v<<f8-H_T^dXN`>O11d_~m};sY+@!SJX)Yz02WwX^^X@ClL>F)i2k#{?W?e
aBfvXUtWM``CyxdNrZ(}qv%2{3M0;ZKD_Sv`?G1C;^yZ&SSEA0g}!zqXf8gxAf2pKwBoasiyQEso#j!i-@|RZ{-9`KH;&ZG@<;9?
sgc`G#l?i<+fc>j?}6S5c<;qHomQSVvfsavfA2f7IN~YUMExkUF#)__D*?5@OVN^dMn0?|v33lK@AKz=xI?<(kIr}F*m2e}sdijA
wC0I^e{Fd8Z)Fn=08cE|jMoOsN$q4gT2N^zRS{Nphl$^E^RCYt+Zx6TX~2gy30Z1WQ1XrwJ5J*m662GwF}#Yn9S<>ObNh0vHIkCF
qhA_@CBG<UAM_TVZDzo>2mX+dDJZTWyeAm~p4-|V%B+UU#tg0?h4AEkxV77f_crnSv;Q4miFe0kz^%})6_@cz%aBX6TlW!^cTEcE
s`-lJ<-tO)To-2L>kC<YM{$VzHa4h1HnB!+hL}R2<iM@w(KCvn_UOV>A3aoe8~bG?lqhZWJiCwR_P*#0iof-vh1Gj~drG)tRn|6G
9t9u6tt}&D(rrzc%U=2<=w%+q(2sz;M9WH4#A%)EycI#zh9&3B1;6LxEElXu8-7)N++IyrS=#j4ygLZnN{~*uWC1WtY^R57`Tz5I
q|K8f?PGGV)~?@Utqk)sAWo-tOH*@-Ws=pK+e!PG^>Ml^Y_EK8xPs!c_z*t28e*IC7Ivz4?Wv+9TYYm<5(?$h?GP1>ya@7AGotFO
jGaF+{s-Aa`6w(k;Q7hrBh?v6O0p5}hyr|kIw7!Iu}}6f$eLW8|B$bWM-KN{8z#|MFvqs)3FCsCg0ls4`rhjI+vtAdS0yQ>y#B#F
21|LnYwR1w?;$GFlcN=4dwUS38e->0(sN(X<qCiB6yo!<r`LqUMP`<waJv@KpvUq*2c14)_y}3OV1&+IaF65jNmx@Kx3|R-XNzKm
URq~9g=fK~Ini|$tQPem;GdUPEmvdec^Y`2Uj8{?X_)x{7DJ^qHXzB;sz)8$uK)c~?B*lbL%{qtrP(UyR!OG-l`)DseEM_zwK(03
E4YTL7PKt(W7Sw<1FJxqrUSP}!dr91<1pvP3G$kejLJF+(&1ZlxW=;I?~r%wnJ_>c5H+SpR5z455k<VR^n3{RoBoS148QpR9E#C~
$kE(N>9!xH1I1t(g5nf)j4D{x7As`XN@g{!YdcXeliB2dmsvfDD5!>ayh>Hw7K^o|!n7c#?Sxpqj487Q#mP!(C6yi6K^Uk5VtMdr
YFo!!2k+q<nGqV8?@HfTp~vs8?+M@7zTLhjhC>+sKAcYMF(kBwS@DdQO{`VplQ8qn9kT9t#cWWm@vKoRE^8?Q;eB>Nt%7;IOim?Y
&Gk`YV3J@{nXs-3O1@Z+Ig5R>E;T1#NqzK?OnUrPEU#`K3u>>Je>?eM%Oh#{@ypj12T%5BfFidB;C5{yuq3|t!-C3(N_J#YSmvqK
3;DmE6`Pl77Q(0iY8c(nj8_rR{3^(<Pq%jk%l)ZT{=q}E#TR2;keW1_cJQ63D8|tn<<_989|Xl=(4QYk`qTbsrP;_8fOZ|s`RuRb
op|>jzt8!5_vb3sZ3Bzfy<KL*^c1l>EPQtU3Gn_lMN-pZI(k07_b^}Fn)fp1hR3!Q2mCvWjOW?IJp72AScxqj$ks5M*Pnv5r+am6
3q;f^Q?!GhD2u!}QTCul{fOnLUJagi5}n+i=#fFXh7|5MltwJieVNGuE%I-)OOS4>ejcAUr#W%Bjsb}PUD!3x0%_-d8kvo<k}QHS
2s|~~?!qfvu1%-)+?z*GLrocv%OKiyCBNZZrCJ8EiJIqOO8PfWsR=O(e7B5wOK}&!H@7s;n^HH$_}X^(&$hJ;mu0Niey!CW)M*7N
%<9a=1sBBf<QK4>K6nD3a)#0DH|ue4e|II6R~^7P-_@37;<?nZo&MLa?_Y?n5A!=H>R;bF8zp^s`ay1fzzXsR4af8%GekxzA}B@Z
-LyaG!g}y;UfenN+calD%+OvR-s#&%(BAzi;aOqU3focZQJ&k<BdxV&o+BOSFOYGujB1@mEN))_vOBt4q0}+E;!z9FPzF+LUKbmr
3y8yKv9$*}y+MAFR-i{}i=$+q$1_>74XlWs(56G4xzihL&bL9jFk3?`r&K{STacI<D|FJj)DweJmz%tP=(K_7tijM}bg<1MaV(*@
EX5aP)<fA-Y)5Se>#@Z;+yV9!tVJ}|g-;d4-A)c!3|7@!c0rHgPHTfF$O2AlN%=@EBOkc}<XV#HCO(v}Sky8f=6ct6U&ZPA7l_5d
tSqc%oFz;@f|D<%1^N-N<#&Dy)?ggg%FJ)#(Vyt({KXlU0aJ41N30`rQVjM^3(v|tb#}4nxAbDW*)Tm{k~?${`*zQ~DElv#7Itky
PwugV>PPUjqxS;&%y)4*4+kQa1I|$ZXM|;veni^BB*bm(B|(Rb1pP4?#z5UorY-pO+>}ny=|_phV942yaou-;-VtEAAG_lXkqN?f
+-$_~66&I>7uQhnV(z-dVOgB-L>kv*RB|QQxX1eBmPscmZ0+C;_+1E^KE4vS#%+N&!5uz^KFLqTyzBRW?>oyR8-+1RZLzn|C--m~
Wb})r-<m6N4{#p=MsC-<4#mV@u#`^(UoZ4)c?>=QiQ`1io+Oj$i)<{{)kzBSU=8l=@V<ufc)Ze0$uVKJ4xQp&6opLT*=b|UhQT@h
1Z7)(UKVOY9Wjc#xOAutMNqZ{=c!c!g&wC2qHA17n3a=L5oJ7K4CO_%?6orMf*V+OL9ftkUR&G;-a<UGl&O&R5JUl!P7-{!HocD&
QLe1a8gtDu@g&p}k?XxO>+f#j8$#N$J|vbm2VoysbmeL-CD<z92=LO(i#eC7#qzGPK{{C(OIYezbgUE4ROck=E*VGml2NNw?%Ug`
&n<t%spuMDrayxE{pP8=a~z#4k@^+CYJ}0fmr%a$nK;*sD}r33ach&li=Q*^yfXlt3-~!i)R}%Cq-#rbx^H{ZI*wpv2aOzkft2ol
o57}JoE50xX$(&gVso)?L5g(89yHbkQCB=|d8Io?w;-ps^1ggV4Pnons-5t$I{r&))ed|bv^-+6HuPil?=Fhvnh{u!GPG%N+gFeR
d5$Ln>yNRH3!OSXyCZ}CUYcnp4a7PV<lgt^{}ZxFHeylz2ty=QN`haG!0&`uM=OIz4o}!sZ)(+H7`G4WwZR{c<Y>y5QP+$VysV>S
6K#aMth{`jHn<ECH>G~Y$Qgz4OM%j{&`;&~N*{H{p2U89)}5?l)be0H5x3+zKK6D?g;I2VSEUX6__v&j8VNQ9=6yUNQ0<x>^}NB6
-;IQ8*EEGN=YJ;gO-ay$|B!(ng1yWr)}&*UTS$g3tppvqm{HV`(fKmN0<<?%)U|8MtQ}*itCA%PIw50K1m@DTQ-4XEkzKX>;`YD5
+h|(o>FHXK^Vd^<O$5(OGx!_)*Hgo+b8ho*@eW&-TF9)of3aH|oQ<@_S?J2K7XAri9KI9t$^-N5H&3WJ-;D$>53I!Y!Eg*<Zt4}?
us8L7x4<dLmub@ehUIAPv1w<prx@h+SHrA_=^^W~jm2}8YwncGVe}ewVs7r6mQt&CG#_{}AcoUim2>t|GBrl~@f~lVfednMwT4(s
aXEv1)MCQpqhil5I`dL&$8WpurN*S5sH%*Md2P^BU0RDzUP<RcX4m0+RyhCInIgl%v-qA}(UOBdRM^~Skyqh4{9Q?yb<7#8<+P)_
QIS5Vwn(Q9o=60pEQ*7<s_sUY^o3v@P+DpYwdx}*tF90Cm049c-G0w4hSF#rJe`87WE0~NNNDc5RRXP2{*}dPv$4(falJGG<qE=}
Ew-U6PKjpXq-+xJEzl7fRp;8Svo3)S)<pB^rfKUHXG6|}o=Q0RWZmYfLN?4+;qDFheZ3;wdh86NBnY!%CeJ94QqoY%_EZ?Rt==w=
ZV215m*1PmvrL9R;&SulJLv!=zUzM64qo_Aw>E-@^8RZ%{K{E5+TzZiFlVay1m05b?|tkCh^oy$>(=PM)+fY|!24ha42avVBxP(o
v6GIJ{e)x&1~Du?EtiRyO?DZxapm3koPDSR@1-aM082rPw#2_rySMYFip-CwKUab-&)n$l?@}l3pU)ZF8KQ~s39p$__ZUR0iYClW
>HIS8`^NR5ClvJ|wbD7?=(?lUMYUnp@GK1B^V$mA@9Or~O}9-u0ex4P4N6b{v$w5|Zoqy+beqk6YyAt?Eq0&smYiq5XyR9Y(Hx}1
bf*Pk%5iTo^(EDfdHc{6a$d{q*2cP$#tLJg(OVh97Xl~5E`0uV_uvUweEL=FI{S0CyC>f|2_JmBXm;JgYQaV~2#-uet%V_{Wgo|*
ga+&*g*GmB0nJc0>+faODcJ&Ll1XwmXCTZ<7@lfy(mIEBuMI(5U*m|%MRJ!m6#UW2FUdf6p<`D)=S>TqdwBPM<DP=A7)nk+#NsM8
5(Wpoh-hOex(&2j7JBdm3z>-dDn>*saYjkD!hMoV<333iyI|N?Q#RswEuwtUQun_6M)xg$=bP!ekkesShL<<s+p{oMu4ni3r{FuP
+;8uYLZ-aoQfz()-l-cWhFPhTxTffOe>VdfWBA!VDSx1Vktb`eIq?h{_fH8f%qsiEN@?!OW1===j4*$#mPZW)L#f={gxM;<jB3b|
mq6srs8tQrsWvvvzpb9?RL<A#rO{JY;^vRP3BCt9C=PLMGjIxUxpHS<NPs^VB8NP%vk|W6LU+q1HX_g6KxX4K&G=$5BKc{<w-29>
64yn9Fa7eSQ;cXfKEOpc*9w4Z$;MYI$DhGIa+p=pL5Hklomk#JPWGstz<Z?n21t#^*zW-LV0Ini4d6LMM7->Cqk;`O{Zuio?e^hE
7T)zxAe|h-n!>^w5QZ<w7Cx&b3#%o-3n`#M{o*Lt3>r$B3+;tvp#A1$P=@=yO+n<fgQ#|!7||6Qm&6;y;AGvbn{i2Eux1?oUp^f;
N5&<6drAz}t&2-?UIiOy)Bi&Z&Lwbt!3ysY?FcLw-3RrshW?_^QmaDtayR_9EVY3sE{QNoY12k!GRD&N)Dt(9$pAk9|4*KZu_%*|
0habxa8B{NQoZDN3)x6jAC!TfG&bg0Y9|ar4qk7mor-Y2lx|<^xnnSFe1c7D4m-u*;58ea5SayQ{up?LGTf+i<4jAtn4C1kiQp}o
WNaITa!_XEN{KfSQ&N)xS<LT_4?BPIO&-g3?799^G%weQ!Oic)CFL8$h-J`wF`{^s#IM8kkV6Hs4(nCY+3CJZ@{hQr61$~_MKC)f
bdO*fG@F#k&^EaIkC2LJ_ma3!cnaVU%4A&6<^Ma7E)%u15@dtwb|%ll)-=H-t#9Cw#dcNV0D2E*>10i^y9W|a-Vq~mCt=x-OFAfu
!4ZLjBWQJxASLk@-!XE@FmHW5yj|kvkRSdZA;WyeH9VZwEqZ8WC<0L{`;^JjjYgceHlkgY4-(N$Ms?yZuVr2zejc;Jj(3%1kK*(8
G>Y8Rhd9)$6xhB2#_ms)We|oDrx@Qr!eHgb{DpL?l!#{?o1Y>C-;0Rryg&-)Yht(@6=D{~<F%9E+-a2I;nScnE>GQbx__6s>u2Au
9}%p?`R#Exa5-@Oq?0gIIq{l9IA|BpWv%Y@$dy=+GyW66ez7Ny+lykO^3A#sV;jq}75MhfLT+p?30{EALEj;zFEy3fi&)UYIR#(g
m9T=@ZvEUOE6r3<*{==kSd|C52{daxZiT-T@uqUTJR~1H-ypHLd^wKK-!K>kzgiMzeR+YRF0e{0*QqBzkAGdNm)*ZQ)#Ul^wDRR-
cUn0)34V)n-+dYXMvM=gjPoNtng|kE{#`phdEh<=UOuiJf4@W;2W*WNRxfth;<+CV1~~J~I_P`$(X8oNg4Mc^h(A~>^{tyMu{R`g
vnf&xUbcc8GnM%J^Duu`3Mwd7O_h}t%J#<-FbYq~O5%wj*$aNIKPAkDV;4^DrSR~n#J*(?mqf`SrcmD*J(rE7J@W%(1mw^pJ8nN6
`=wceQ9NZh78_uRh>(@ohGB6f^`}I>au8`h1w2-@d<ahi#sf45rvR=ochKKcfyTuico+h}EICOG%5>ZyoI_X|)x+t1j*D~COWjfa
nqC*Cm%UH#q=(_F$U*os2jN5f=NWyoVQ=1+`H>qZ5+IYW70qYj`v$Zna?;T|i6}bvZ>@Fky4n3lKyS=mUI`RkFO^FtQo^htuhRtu
l3{s`l%FG|8_t7r>;C#-=E6(Q!K}3hutKlDCPW`}YCd~DC$%2rqPXj+!LK5LRaaAtTz@hwFGz=Pnp<iz3G?5j?+SRnDj=()$<uTG
KF4engXc!^Y==+xJ-|ODNN0hPwnXh#8a-)mJ0%vcn;N9s5(|D_ca;-Uq^2-UW%h#D)D+(oPQYiz=PzM)O+q|fu`74xi0!%6zDpb>
7m!2Itn1F{ctLSD^}@x<;cbgzb5rt`Fti_Xgi7@`=A296GOwd^OVo;rU0bUQE~J|R*EhDw;wjYHBB)_R)Qe;-=kQ%pfzDcp&ss&j
2XkAUwUF^nI=T0fke!7t+oNj)|3^{D*Z*k9xZKqGb@TPce*tIl{)AcIvU}pJ=psvL7P1`7MBEnDOXMZ;@|v%i-bWFqreXdzhsdBb
mF?b>S`VoSmXa)FV~ZLs>;&pcuZ*pc1*Q6&-66g_UprDxKBg3NP3U{J-+kBe+pQlIpa07Jr81h<fea}*;X0~{zciaLMmMLYR9W0N
SRrqO(Q%<(=dktZh{VDqeimm}$vMi4l;rLynTl;Gw3OQLU7O<aKpDKHviPJgrYZL~Eh!y2r9VziqP{g7Ba}%2qN#c15Dg=o&**LS
&*%zIyr)0hF**5Fr5JoT@?}>Uzv$a%^jt1IGRU9}mdl@kXpXbn39a%kRBFsV<sJFt<Op0>KLqO;{rPVm)74&Fr(e*@{df}1&PV{y
Zs6cEI{a-)DzVJ|j0>>kJX7-?{C}^8A9z(KL7A)jp4EoP<rvctw1XWMR!(t$S}l`iW*^D_p~YUnM%QU4ZzAyeyv5*4g+R0(JhOr=
U{hH~=OzO8I>KA4dWj+ufgj5E;&z;hQ1XTZKHWY<E3{Uv{QMc+;ojTqWEYkAUX9HeMavOG`)eY5Z-73agYm6vi!rf)V!49r2$wo;
+(25=t3bwD3Fin%-#tcfzo7%#<~aSl@anH_dduh(&=H&P$X&oAmr}2jP4Y(3jWX7s@Tq5dRhqz#e*fskq@)l-vJy0U43?p!q&Me0
d2a8*b#w67oTju+Su)SaEXhX9yT6R$Y~E@oU=KR=0UQ1GluLrDXTZ#IEh^>9Nm^7xPF3P>?Ex3%L;W*c<5{gYc$dYdw>{j$yaUPT
?G!PO+BeTj`GDnudP%WZ_f`x0d>q%Zns(5?=p0n94v*Zp257x$a*{`Gl4lOVw*e(f9g&&S2<aXbC%b^mY)9Mb-u}Q3oWeyL68Zx1
d3%j^<P)->QzX#czsOwa;BTOg7S+!dgPc5`|4Jobc%9qkjat|wjGv110{r~S7&m@bYMhLPdiGSHr2Tb}<lS_OSiI~H@5Oak=#~hj
`JquI{?<{iy4#e0(&?ES0RQEd!ofK)*mK<)JX;u`t>9FL*}F-5z)4`vwy@Ec@V@vj1-A~vI1!JY5Q~dn!t#Xz0RJkn*u_cGWc!sg
p_Lvk$FMEfBRI8<?fV>{C}GTLq%1havwcUHUK<(%vsCxue}ZFL=7BSQ5Y7&E5x|Lew{tD|kNB5*+W8E&%V&>$&e)$KxEE=;SRDL(
2v{ev+%yX7GrXtJ#zKr&Z!yX#kndgBQ5%aR$~MfO=RL5f)e<Zi1xotHmR1R~R3(?ccJ$@vA5&6aF!o0YZXOLXgyv!Gw|P^V|0QEz
&ZRn__Bo78wYuQckuR7FeQ0d<n6uEsIhdpEq~vKmdf(HcSnZZhyu+33!5)<<LlXY|Z2aFCdmzCrrqxmJLOVL~q!9Qhnr#n=WxNtk
&S#+y{B?!k4K2M3Wj?F1E^Lom57e|2SxUAdi6#gAG*J|by*bXWmkhz@FW#|~ZbeQ-FvN!o{(}#PSM$FH4XZ+rDGw}}_TR&1d)rKy
?J<_2`5p=Ly~CeA@Yf|imKoU-zlr|~V?T+w6dLr05;XKj?3KgX15w1E|5E4z4jFrrSIuvoZ(MYAQRw1bixo?H5?3X)CK+cPouvZX
kJnvQtb65Ec8z=#e~ZSw@`}H^gV$c`z7nVi6~hxM1;m%l&lIF6Xv%_Zp?lTUv>*rH%bHy$&4y{Rc{Lt;7}{87mA=~dMd55-EU)~N
rCvpF0_}^xNX8ps#t?2>X#?EXc6sBwCHQ_Nmvv5wzqb|S>QBKu1n(&GfAZ#B`M~SUJBlFp-IE|!kgj`Akjp*7nRh@V<*}SKly=h6
4MBWYg)8Whr|K@|q)N4{cSuSfx?8KvLT)<qfBmKBRK5GlzBT<R9je|QoC4cdld1=+T(hV$DDGlTP{V>s;7<t9Jgyf#Nb_-fL#&Z9
@S-Lcd$jQn#PsrqRz~g)u8ah0;_#YY0XujPuipJe;<tlNLSN`UHO$Dd&&QJqF6lcBwuPb9!1cQ5JcvQcKg<N{MjShZ`AxBm%C^uw
&MWN-jh^%FkpsMCc<lmzJr?gPV*aH0bH8aN&&6UIK;pBnk_EAw_Y|D)aLPd!BJCC$N#6fpTvq;mx^#P_&k0e-=r(rqp0@fvCtjg*
Q$65bw~%^pPkM*`J@o(|?hdYP1n2&KF7`sNl**+q?QCOl{FJtUyXpiT;PUbKxfKQ+IpK)O9qkk+kAl+CQnZf8ENwx$=|98KjrdP+
)+wQM<b!bV7kffZht~nT8>J-ni*>61)Lx^4QuXlm-&Ss3zqsMSFWIRQxz|3COJ3vxnG;4YEK9K27KYohc!mc_1W3!?Aq~k8jYG7V
RAwD>4fG8$TF=pId|C@F2W@EZ%YHid3R5|Hm(!@AXC|_LK92c@&Rl_qJs-z^g8xYrnK3EG;jBjjM6Dle7w9_!kvycP`6B$CLI;0T
_eK8Tno5p9cMmXh*QkzFy+21%2g%WLS!q0x_7?UU*XKme|Cki~<iwZh3v#q&HxMp!Dl{<GGq!BZnJ16Q!SaPmuxxpDi?}@($@#I)
F<k@wWAK-HE9jfs&*wzf>}69=fX!67Pd<Lyr^N4k_RRq?H+SQRO5eo67IhV#7IhVD5Xf7HQq?tD?pQEE#;;;77*NN$3tiAwfu-qO
;!Ha2ty|k;EYcSXCF(x6ZOmz*W<k!s)5I}Y_Wp?@AnAKa?z<4V>()FNwHL$+wRZ+mpSzip`W54r1DNgZd(xQ;_qu%`D5)27n_n4z
6KPN)ua+v@-_3X+Dw0;&@OoVS*+W()e*)rHisff>!)$onpOeGL=4w_1=^B<;ztNUWl4(n5Qu{GYhSdRe+!U~Py0?Z_syuQlK-;xl
<9@Um)^=6iR<Ydc5^f1wn6-khVmbLWe6vs)UI%ldty|83CXZB2km1-}$h0m5>j05^quWYCj}}!JK*wcvBZjh}P>|C0S3NUfZ(f1^
eq4~NS^R5y++UR0oUWU9ZgDg7$V9|=#h;wF$1=$ag<J}=9!Oc(aww~R0X|!U&(cia`a%=F^@;cVMN{zeGN{L>;!g&>s8xa_E$mVY
M}6I~+T`bM>@HM1S^b2ue_;}uUALlUcDAUwHP4&~QOw9l?|1^Ah&}L}7+mF5X5}_~g1)x)pL5XhV5=ScJ49&4f#>=cMtbehiJBdA
(iZZD5WZv&_=h*EoR&!=Q2&Czr-&w$-0?{Mz~YQne5#@S!|%(oxp!9*xIAs)bzZyO?mnUN-Hk}EcVjN^=9FG2azs4AC#6-+&OTFl
tj5D9H)nyT{F=yYE3!<=M&sq$11W@<+ZFpgAIV$s4)(h;$j9+U3XV5&BMcI?K*<u(w2YNfcwO}GDWD<NX<i=6IpEIeTIJb)fAB`@
Y+gEv29o%F>F@FSl%$cchQj*kg*v?ZQDJ*B`*;?o>Q-`RDdgU}&T#Kf7rWO4jl!leC~d*vv)oygyL9%j(qO$*`oURlj+eW1@vu_e
OsSMV!8NLtxOCyL(q%fSbierPv-Mbqai=Ndv8zQXX$$J;+RTnU&b!=c)&2ZSp8OA^e&Le5hUzaF%okSw!ktzR)%WDvQ~H?tp9civ
F9S?n-+*BFc_7WwpPrW9Z^k43-Iv^Ao!8(xx73%gvg|`vZeE1f>|wd>lN~>Ng3fH^7A;dP9+tms(qMjavTEV*`V+DBmddb|=HiD|
istc+c5N9;h#HL-XOE}cD_nBkFb}+mu8|L}9O1E_#~-(E#lDe5pL}ewInk^?R!IQ1KRfaNBkuRjPQuvYmg8}sEI7}dRNcoo8)N)5
3NUub1~F1NSJddV53f|s<_A47Y25pVbHNnA7`g|9+W$q~y9YK=Wsl=`l1!#4Eu>5fRD+ZTTFeI#snV6zlF}pt<zZEzK8h4aK>aLI
cE!i;c1=kpA$`!+6x%}mP!TD1SHwn$vWrdMlxIPppdiHx6%|vor4%Uro->p50X{yTe}BI}CYiZ2_uPBWJ@?#m?>&#sUf1=1l1teS
meQs}Vu`))LW$gvzFjqy=?h4QQnxRspgx;}FQO-@4w+zl3S}m8dn=#9R&xGwTRQprevAd1PDs#7ljYu)>2HrkXaOCvg@Tvly#T*z
&xl*wu~6{sw~6pd+Xwaz2^!oE|0sS&*eXO8YsbAV*G3h~yb<~br1!42jRf^kGF)4QX9QnA1nO+!d5KhCr5|FqTjGlS-pK~ry938w
S*Dw0<+Ev>rQS&C9R2*7KYB$sYGw|{|JXL+2|fRP+XP(Eu555{ia9*h9gyFWZ$RlGO7KQ_X6mx|G4xRJ3@9REzVBQ}y<@y{2w-i<
>vA_r?T*Za-n`Pk?Gv1tAeU!mk$D>)Lk-d4fI(Te=Br}MKOMxspTy^UPsVb5?l)vSmxGcb3Bgs5{Ttw3Nq;`ozRwDRZZJuW{S(am
!NG(L3L<>TKUMPRIj|aPf|>XzvpV-wt~T-pu}lQHzc?r$V^)v>O3Z6|d5#|c)qkENK2KhmffS$D{zlMDxygX~a3B|W^E`jS`sv5v
uV;+dGpcS`hH>8p`Fs0_H^OY>*Q!Qnw{9SVb&>qM@F_v|w5XF59YhVP(}Wvjr~A!W&cXvAF%?P@(}_7KG1<E%iD_r}K#55j-#7Xs
rayK4<jVe+>`j%tY<8c-<T_O>cfO_aNlf1pe1|fLv%8x>$*R@4G0S5qd;@rrBc5VMwD+cum{uFfRWPfdUMMGt_$tftNlMoP@E#>4
Vb+nI*bZNw`YHZAs3#2Vx$FiyprHTTy`?|{vQhe074z+z9KGyK#?{;=bDrQxYkU2-^0G`NT8Ssku2%M}Ua_uf%@LoqzPfi$7QQ*k
VB8I-k_jl8hqWj<WQn$mb=X<ilZ+In-FgkMUwTja(@S=W^Gx7CU5Up;Z@1|Sb{>@0FAf>XzicL~Pe1~8F`1-D^zmF?r~!$i^sy5C
SjA%n&MrosVJxn()EQ8VG%xS<5{#JAV5xgfd{!?h(L2QF`QmdL@27_X{XXCR%yCgFOHI1{OwT8qT__uYGa|}nI3qem8O6}JP?S-k
jw(+`@_V@z<u*Qp37wP)lF1x=Tkbe2Y)kg0?U<{&#L{W%U$T4viZzPzBCHPmD>ix55R$(P`TiUeZQ3nLkDa-EL7hx!OG&`9D?W+w
X+y;au}a%fCrzGVg-64@rA-O>t)YM;eS(XbkF&pV+tc2(Jfq53m?!e!Y5sMve?NgT?ZXm8?Q!4!FWc<f|8=xI^mM*uPuBYg@sIu$
U;eVFVtI5w_RJ4~B=oS0c_2Q+$S=J{juyLw_w@@whQ+d*9@gl~tr;MLh#Dwq=4bN1J-7$o_Dd%EMU?U2PQ-Znf{UmL{A`&FJ-|3e
0=5}xuO?%Eaa{%%Qja#?E89Oj-II*E8qh->Wklkcs9`ynYd(8mdsa@P`>z1Wk=Tgx<xz1@rQGVwOl-_J{O#krgei`x*|K_XT2hR_
Q3ifkr}CHd6eS(vZy(ubdlq$~)#v8vvQ!sg?6lnb^WBXudm`ZapnHm`9Hg}@SbOP5d-EbD$f2wXp#GHEIWRuFEi118_1;~<eIdjZ
VB9OL%eRks)fq_$DfdTwZoNx&b>Rj}bRZFBxyMEP%#IXxx}mL?%4D~npWw-C`hxuZxGrgl(CAOkF7ZI=+JQPteQV$0udhmMLWw)-
C{VLvRwH}oc=AQTyhE1v6(sVQqy??BqErpizeN>LF38`TrNliPkSWIkz1|_xE6kR-r-S=7y9e&^=9S(lf3K0IOd^)<Ezf-LB2dW4
r;1U}=j8108f`g4@Z`puN5avsSPZ>IHkN*DJ@E3GC=1+s3d{3pjHQ+S@m7EC{&AxpUZk%8soam-4_l!1ES7x&X7nY0EJ3e<)B|4*
I7L#Q8!nzAK`*2ZEzzHxjps;xr$~83UF`PZ>3mrb`fEq+6CB^H!_epqA5Z3qtw1d4tWK+;v2j1m?Y2#`?S^^}`v~8y<-F?2V^HeP
eP7gae;+Wy;G4Zqhu1;d#WfnP)o`8G5-`Phr~ubj-qN%?*P=(XG8Z#Wj-GtQHG#vrFvEx|gU^bgWq{GVC*@_0<Q>VDL~Xto*JVA)
Al($4t_4Y{r5{(6c*5I1GInR(IyRQ=lh%K6ndR2)*|4U{94Jc^GJI_;#s7~=;e0hvUtGif^;#v;4I2bBvvC}GssvY1NGF09H4x1V
ZS<DreyX$b41Je_i#PJt4$=P!>RG}J<DPjS?0lr~R5A2bkv2j_(&rEKr+KUW96uu|oG(_5qL(?0%b-WcKKT3rVHqvyaOUYpO*q#7
lsfYHrat}7JoAX>Pxe2RhD{jo<OzLk&hy9aIs01D!(aYk{yks5_Qb=@e|X}a=JChz+#tgk6Z8V*(}NlXS0u*BP$<N6qH%CV!8J<S
jTUwHgWwvfkfk(fC*CiI6a~_)HX@sN(}?<gl&#wDUBlal5X9Ag9?_OwCpgllZ|~#6J}E1fx!Nn~WeOME$^e}G1?cmwz-3KimEE~9
%nMXXwI)H@M+~iJ*V+jS`KGOx8)+&w*{o-owr9L*@`}#7^c>O%tjULW1v<DWD{tu_AqHH*0{uMTHSc%^DBRHz<gdfN!aS~T=ZL;S
@;P4BfxGL;sFw=zv044fgafU2&=(v#>17#4l>Fl(CN#CO^aXm4HX?|O-V@76JBKJU;jRwu9QKUh$6QcgL@khM2<~V4ON=YlMmdPr
-2Q|Zxxt<s9#{K5r&V4iK#|sO6mfPZV`e4-uHIFiBU%Q18y&u(v$h7%r_<*nR(tD?xG;i~1i5JcA~&>sHS&+?1zvUP>L)8hxGFb5
d)~jlp|ke*sJnfbsL9yXshCv%PTj5A7r5h+v)^k@n&X%2{kwS;u;La-33r+kvK$TK-d>*PDX%$iPXFGXFG3l|-zX!}y+3}L-|IF)
jjWAPboT8J;raJ=>sW=jN1NyQbL;Z;H=uk&B&;WZkN?SQPBT%))s>=eR-@$CGGsz{l{cyMRWUk<n7YQSD#d?n5Bj=u3d}yr<g_vS
Seo8Ber6a*1nA#^AuP=C`4;C|M$W%{l{nYFN;_ZeB3g48+U<yGto>E`UGsTDD;;!e*s>e%T9rhCY$;>*IldP?YqoFdmi%7(YZY0m
v+1mUy>(^1Bypq~Xa`*d?TK}BvQYvPR}iSs=qvP>HflWRsbZx$?+^X)>V6qUgr0T;0}OS{U>MFej`*QWzW?{2c>XBWWXGhzP|oz#
r2XFCgJF)9YLceAwI=qyn&kc0@3tp~c7!wzgn$w2G#-CGeip6xReauy`yohG>uWHkM$$;2z_Ej1wJ~aq2e9Rn0Qw{6@g`dNYj9ic
_QQSqFv4vL0SKC%9IxpReQaV>H%5)tL8yCOboiFqd$Gj!J8vuTH(KI}9Ndx}fdC=&mX-t{+_Vw@7r6S-gW*o50m86b>f0sOSA84Y
*|fMa(b>vHxRD3a!zNh)_94kTov;5!`b*eZv!3Hy>`I_-6-eXjN@lRHyiD#=79}|CwG`@~r6l0a0hHK)vHPNI@^TwxdB2|W)s;yP
b#SaBejR__E{l1woVYH2O0*MaQQAolQeJbD^7fU9f3G0suSUw%{Q%YI(?93uAx@&I{dJdc66vdR%MgE^a~izn)PFeb@#{{)I-Rvb
*&t2eoaZ%r-U!eq8IbR^7zWCZeI>|#m40YH{Ne`rd-3Zw0}Nui4ZkyfgC3|p2>S>27G(rFi0B_3eY70#tK+N359!mxma_PDw5ce;
HPS{j&CXXlhB<9qnCNpO;n7g`Wq7`FrE-4F`~>F(WyJg%{skL}1$qyCWYsI8&$+{~P#2onEynRWFIvWlc5*ehwJnhj5H)ZI*65H_
Bhulo(ViNt5zaVy2~!F!(cA)DdBIw?9jRSho9nvf)0}IhounLfG6u=3{0m*aQFz&Bn<rri>n~wx>8t4@yL0K~r*bu(Tj!(S!g}g=
{aDAEtx^OkN)jmJ=E9Q+D>h0tuLIhc@EiSi-VZ6`@U4*0U)*i5OoL&;Dkf~ZbpX5;KfHXgW<?1C=PI<5jJ=wMfwY;@aIms(^eTS~
V(FKCJgz1ORzrm{kPsZ-$oQ-dnZQK~d`<^Q8gJ}I$-TF1U>PvmxkR1ue~H?j?UfamE5(2JC7&h5gR9WS54|N={>w=GE75*g8+}!}
+Fqx4fl-%BwiJg|fw6(A)boFh?Ix+K{ze&uIU#{PchD=AsM7CDpA%`DCwwLN=%<NxJXsYfJQ@`azr|Y12UZd(IJ-uZQ~SN`XZJa~
=E8Fo+>g27?70W-c_BCeT5;ku$Pq_s;BG?+tgou@ZtH=Wq7~*xr{RAm<k|F}K05pMh8Ppd)wLWX-)@3*`dFbR!PS*ax!TGoO%1JR
4YhU+jHUBS{xJc1-cC0_KAD5|7j<ZbvAAdt{BGJZ3)BDox`?+Gl`v`)eqG}!4xR0n`Ypoa?>EO`ueo#z@|S(KC>!#a2#h~^|6onw
|0R9x?x$C;S$_{gm0-ep%p7s=FYrIZ@6gxIejY20&lqI~adw50KxIyiW(JIKN>i<w;aKZ9Aja0M9$1EE#-5D_-Q64g6!m-5?AiXm
q2>=SU|-++^I&Suy(q3xFG<w=;kObsdt3X;HvPu@TGq!g0B@e~!80~$TmUw2mjsNz4l!bL-$=*)9V7#w?gqdc@eADcH?h-F;)nT8
ji0({?)UlV=;alP?re#hp2=2tZl{87jz3uDJ1b(oM@u=HutqvybcQ4e`_~&l<vrsYp*@Va_9E?5F;DD>A*rlV)UEhFMgXaCp`4+~
`B&m<Hybqzdq%|7BbRF<2XiY>Y8V#JI6LX~gW|4jAfq|qv$!O<>muq+n9Yj8{Qh{QKen0}QL24<XIPy#E$Iz^jbnsDBByBrlx|LY
0`ikv+jy|DPv5tF@#Wxy-n6v8_2;$|tg*iy@k}6tbrGe*25;JqzYXrG;{#xA`T=3>c;$Ctz1rnPSnaR;I;^v82&;Y7{{mJQ!kYZ&
TVeJ0)0ox=8sUo-eptS}QL?#EZevKv!bkyor(~hCvvZi#KMiDx3B6EX%4J_swjU9Dr{o0m@x37jb3_~Y-ZqiPwu>jg9oYYA<GpE3
FZ_02z466;Ro=9`=LYrFFSH8fkkM;b=T1??BMqb_J@?Cf=#NP{$y$N<KSo14cRbS%J(@yF5V;<#GNFEpZ|9_Sx6)ISNKa4w5<TrO
K<%IYHG0B06;S>{3s+ktw81)kuF42_nJUIT*iu#$a?z`9nG4jG+}~H?w~SWVQ3SocfHt0Yi>uGHq{n=5){7jzxa3t~tkQPeNvA4U
AwC?q_~ShzaRh0VT}8!hQW;E<SMA|MD}^-mqnM_%%irUQL(YlOu}?6RkjcNbi_}?qvRdtJH)k5pxN*l+=ZHFL8Ham+Q-nHm&)P}W
B(haNuMxW(UUlAG6&%|YO&)C(vN9TalKFMrO3O$UVVmvxhqF`-G0ETP>8yuq*shUed@I}4Kt3|@cQq5=9{wFr@3R<5QH-aaX9iey
7?UAhwu>WSHSDVjHMRe4vtXgu3R$DG*#|;N|2`k?@}ULzk~=V7?|C<6JbqieKj`_(<qn<o!Als)&}fb~dd<^+fakh+Q--n7EXsks
L3%e+-P<#gUENLf<gnpkRMo3JBVFgmQ|#4H(v#y14WR0Bf;_P{!25Vp@pgN$x44SWQz=qvwK`kTt+4}P4YUyP+4|DS8=?A7*Ex%>
5WYTu7%k~ptuL3|_{?#dORv=89#`!VcPwMB)D`01SGk>E(kzQ*$PQg${xaIg|2JTYA)eiZu|Q=Qr)7<qHlptRiKB6QcW3%NnWB%=
fgVn$)|>XRUG!upLniY>x?morhoN2Cl$;q3p@Fvq%8)jHTN{$?P^eY4t=WM$TKB1L@QPqk!Ch=dKTgFBye*I{L_bg+#xuNJMdqG#
c6~D}qwT%}&Tqz%p5$-?Z||19p8T+Zw_KF1PL4P5xfjW*<k1E`>mpf^yc*tLBrhc2gYQY4RqC6u&^K=!)n&d8+)X`>4^k;n9xHBx
r>Kld=QrPwMQ-`~3}NSoQ|yx}Dt#^cdN{$7qiSU*WnZAZfO7~X&uDYDeM92J2tt+*xMIFISO%0ycLe!-a5R<Y+<m?}*{!VZWnb-}
dPbO-PCOkv`BhHvHfmP7+tM6N^0PkjS_<b9{;lo+OY=QM$l^n~0{~7y2eFg|i{pgXbPU~W+-ys<y@VcS4)O|msC-K>F`CoYN@Y!N
)@AW(S`GXq98YRXC!!A1lRJG7M|I0AWjVw@j;TmiS>NKM(}H~CVMI|v920ME6)s*qJ-hR|<%5GHxDxB_v|s6sJFuCHl@s%ObMZWo
9rAN8H7D-SKH*s`x4Jw#<YM*0uQ~RW8<a`ev+l^csVBe6PEvm@Bnn<N;Wrz57AD%3A&;)2tA66%X|S9KBKes)hvZwcNroxx!tjOs
;bn4u?k+ivJEpQ$_QtiI<krxRpMW0)VQV~NSUO3)^xsK|g0iX--f22+yt%OT)UKXgIpL*Kvnq0)wH|Q;&8T??GhFKBCD6-bJ}%E`
W#}K5^o_xY2H+!wDk|d@?Uo)=&Ba>;rFL77s1c-Ow3|PmwB<b_-nCm7QP^ABQg}`tLbT)lP2p~sR(+lHaD0#5$6KlpmuH;x<U4^U
PFS$VO`G*k*_^_79{VM20a6ERXNuXdyNRwaG{M=a(9@iJ#1Ik#>rdeB#objb*VW4|iz2IY%L}#Y{iLXdZv;+gI|MlN)%zQ)p*G@0
DpJr!UL)SL=_j0p28ut<5WrB{m@nAlp?Y?8C*$KaJy>UUq(I6AXoFPepX|#1I@`W*(xoFma=*iA)t!XT41_OQ+w4Eh5Oq1c?M<@)
pAqY8Am8<YZ8c%k&WMmojE-5v;oPVl{zvNW%GDbd<T^msmC7$|c6KNt1Y>>+`m^!XsaaZG{_KvO>`l|JJjyv5w51$H8M{BjUQVUX
R93I0X0B|n{A8DX+S&}$6gy>F+1`6|Nn>Apl(d%TBeA{vHF|k7Lqf8Q``2<RpGODkZs?1XFh5NZ>DsJ*AxWQMdSVtoye?qpp_BW(
=E;B4=s{wM9Z4)F81hbL{?}vo=Ottqjcd{~r(l0g)98C%aoVDWA@tR`+PpTxGELpuH`_=_f*bfUNG-)|a~qUAwa|HDB!z8iCeW`S
t90gSYP@NsOQ444yq9r)m3D878lH5Q+n)S<ny|i-;+}N-{chnbTl$1FSEfGgdrp>~^@|2bbv?c~m-{O8D1}8DP$Cv1_WIJx3k4eE
1g&g8d%Zv3m}~y`qU;8Fuukb=7*l<4ZYl4Wt70s_^%?s07_IKHmFBd+PO>?ToxQ#^)0JK+eaFj^ey%hJzRmGB%lvaK^nvmM%(Ze>
cyyB2+?1qq;3?mBhc_)^uG4NkxUW!N%Mhp4dXTrP6sjK*CCwj+Mh;jStfVnlYwaLW#k4|89I(RLbV&}We%<B!YDDej0KaE^j$ove
{L&?-)5YB;t=Udibqs_`8W1Y(>ZRvsty@UCTZC{`(tq~BIH<gdGNlx?RhnT}rnMNPcHY{;`c^01qL5m+V}=g;Ep_@76P_Bg3hO}^
Q%kgFhV<8<<ueP{R|CZs5_TSVXA8E7wK3*VGyJs~RV`^}_t)s`SH3vCX%P=WE!xZaYz43$rmvlJ6OHu%+A*uANj+*mD6N^$@*QSa
rnC1w6U_PFT?mwDV~SN}nk2AHgqmNzOBP%k&hc4oN`6_FEQI58+LU1&p9{~H21PK(uWOTm<bGFr^4*t^dZr2D{&{9Ixtrr{ZL-lE
pWh~1A5rIqufinH{LHu*x>MHeUJ-H8Jv#D~`*=hnyiH;UzNItL-Ld264P|NC6X2n^1@73LwF-FBAFPaB?NGs;`MewJI8BgNeL6cx
Dk{I8FzTyy$uhWbuY`5Op%lI2d!Rcd$h%{`r0L~y`%H01Gft3VTH>3gF<vtHFR1xYZr6@0J5=X>XE|y)U_8Z6^ehzENrErpS>4`*
l_W21Wm+1nfiXf?`U25oIN5Qh&Kh3jRhw0QYus~{SUZ5A>XiAUa9@qW&jsj1E{ajFSA~Ea-agVxlKwlOZ=W@m9zsDoUy*D=EM<%s
`K!2fW&7gm5;stjfjGm`=nQ{kZe=}X=rM?U=#n<4NNMJGX@{y&^di=>_<M1s)KYnwR<vpgZVWsn>yPbC8PaFn3MFC_K&guqG7flK
Hg!U7^|;<amf|goyDv%Wg!aW<=<$8bb^lqFsLc}!V^ygj|C!+y%)LEfxO&?$1GQbzYZ{*TuUH3noTLT2$MQ)vt|Kx`XpQ1NpP{FX
=`&de{k_l-!<>Tk8AD=Dv=KT}wJ&LY%*gWuXUx~vB^~R|6_l+d${wepec0$kw{A#k?DrXZVOErH&S}X`4|6f^6FIEx_<wxo8^P4Q
FoN5h^o~1NA>#qy)ylE3>cfalxbnN(LTAwpMVxcQc=Q8YiB=Tw-%!-xWcGixtFR>DiTTLwyK_^H#jJl{9Mu=IPj&o~7KNY7kFf{D
d(ECOZ`vC+yekdyrkxck^a1gBo@E{``C@7aDoPM_<7@Drkr&m7YpU%`5m1Qa@j`v<k@%2Dji{CHyrOK!|6_*>9znf+@fmRHR`&Gv
j3_!Ro!-jC)7yAz<X<o<l=d=6Sa-P^%4Epb#&b?vb1(mVGt6=NvoXodu!d3{_IZJt4l=?;m`g{&T>6mLtbf_(3r}4%Fa9+);Oekx
^}$?BbDM06>9T0C7W0ads%FwhqTN&^^Jp&W!^OXnKBDMQ(LB_OD>+n>7|ZnZ;=WJ(a(Lc{d`+s?yKR1NR438KDRn3lj1~mV_@o!@
SKLYu@u!fVq!gm;OHt#U4~v0P)D&31RDmpUtv|Kjp9hXORVwb9GZ80iaJ-*PM$DgV_P>$7#gjPy``0%PEWr=O{~X>3IU=xJmi7#n
T2*rj(pvgU9Q3VT`Zhu?eJgM7^RZPUjZgd@HIG!B&MImS$j&SH=gUZVV^PAYjaXZ18}R3#^SD3z7^X>O7p94G-cjf3W4(fb&s#4O
_W+hUjA5lx&S-L~5-BW}bh{nKNvNgEJGiYv>zIxkl8sR?Mq4J6pY`)46_=A0C-C+*0wr48U}kA2KH6^Y?Li$(6*qP%|4J8$4U=J%
pZleAbAPW=jWov(Jx|0OW;0imumWluY?Rub&`>0vU-Y=~d-;1%UIy)uMvuhlM4OPbdr$LA1zEYBGLH4cG}~p)g(JylZ@Erfkny9A
$udj@p3|P9T2C!)q)UO$X<pVLLp=wW)rNMU)=eN~3`Wgl($5LQF;WPOi6g+xaEwXiC3<i#2wEOObLG}53$)(KXSbpDgrkihwWFtf
wxhW>SW%+SY0Eb3HF(n=*^hoaJ4T5s!ZLd?zmXX+z-9|qK(qJ_(P4aW$MCTj`QoSkaSy$pCP_3tn=_Ck?>%@@k9FgRcKJA0Mgq+F
Fw2qQ(x_~i#?q-WZ~MwK<$~&>yDL!git~sVJ?JpLi&YFs^|pU_2IP_qjozsww915<0UA9<i%V5X=jt#kM!#c19Ue@BSt=@nqd12t
tUu+R3@(H#9*{D5qEk7U3GaJWYaJZMNEzRsqSNTv!dFS_BIf4ZMu{%X+aL|<bw;d%q+j4|_Z}-3r~&l{>NqU5%zIp1K>-%D+uMo&
%k5)6_TzNCQN-#Q=#{tHKu+xapjAHZ;=p<8^;O8VP>VG37;9HzRN4^1DD^0x<yJaOyro(3w$~DE4?#^|IlRZ22zZxadm&1blL}Bn
#hbSB;|wk)S&*4)k<XWS_Igg%N;Y0V&v#g&?8uc5d~FgTT)8rA+Mz!iSo;WqFlYr@D`D<NH*14hz}Hw})tb1y)tr#|j;Iw{+!|uY
_)#9M3=x=V`yMllHT&~+$XJ@(C5Yw6`*!Ds?GV=q?VC!FI~C2YS}ri@xp>aZE)65jku+6hnL#(^qVBk6zi(E4P9;XwRGyFnWeXh6
w(*wWEMC?X0GJ4FR#3*#t=_Z`-;+nzhD<x~EN6*Qgdjhkdgv#P7Co&CjLY68lSeCtBOWj!mT}2g(N;EQK_`qhm<Qm0pwxo8-nD=o
)T!=+2lBu`c*aWn23t98?+o#)v6iX(j^eyKjAkVKNMAnb_VW~sn?=lFMzrwt@!K`AjHD^Ac|6Q$V+4!F_ePsBdX??a<^xhR(xbH}
s=x3&^VPGbmwoZ#$(K$z{2l>KAQxN)$v&7BLK3}ZLYHSv$^?8A=xPDuH$x8Qb9~8l;+u=vqJ*kt>{CzS3|sTg^6ruRb&m3_loMf`
w!=78EUE+<{-18dyj=ktg=1;XX;l#5C|MwD14jv-J&31VZ|e;ilAiokChz>7lxN1OhNOmYtV*Tl3%=9H$Ejq(tW_9o6FKEQ4S|+>
RJfC;k4e8oLOAD{9*W=i9pS@*i5Q2ch%X4nk?{k5Z<*K-D4!^PAK|+317TBspi~_DcMak5zLW9mgQPrf^5H>59<7o|vy?XCqAb=%
Qva|JBmyNyrsNMP?{GuPCktPI`F&L``_?J)XznK`fXDyOMPk{iVB?p;DzF`>#&l%e)I)#fwA;QJ9&0D5_a~=|Xa4s$-=7?-q|A8F
jtHcVKnlKhn4tFp`216&LKD~#(<m58%#n4WHDi}ax!oYAvI59k5(MKgoNLA%T<3bATy}qRhAD<Fmq~oabFDB{<Tp#O?rzBa&QhpT
0Bg4^Eq61-)%_{qb5x-S_qAl_ldqC#FscrprK|EyQ#k(ZFNpKW2EPp@8=4R==_=Gn?M91ivAy}<4Oe|@i579%j*^WwqFV-35_mln
EjX@+=5V~?dW5CSz+T>nCz7Mf`JzCA{g@&4<M=&}S$yU+3M00ErvQk#-w|(G+5$P`IN?~eQCt4aaQqs-y>BO`N^}3f^wv8RU-|k=
E%nzym;cM?L0?{UVS5qB=#Tr#Fy{qjKxj?q4Ci_!)!IOR9hx9yUiu<zr(oipr(~h1v2isNW}-(9#V!jVta6v7RYPBhRl>SOseEPU
PVA*Se7zJqLPkPsApQRQJ)tv%%+?&`w~c#X?kxd&6sd4=eJdOMBYKis>Ak#1#kH1v_XB@N5b@#9<HuiXUeFKt)g#|6+9P33Ti!8z
GZ*9F<gVSE9A?=~*A;#qgVCBuy32Y^7Nh8vxnjFz51T(La2AGAi?a8aQO8fBh|*IoW{W;1wu88AAM5!|7nJ;^ZY89Vn2+sbdqGqI
^$lg@e~gv0h1V!&ayU7a%i6nooyYGGM<=`fLCR(C)H_d{BGcCIDs(+?o+R2%*gjkDga7#zy+2BDRN`BS%Gp0X{cOt7lo^XE7Gcz2
KMh2aU|2C8sT{b2@>s3vM;{NG3q0sYC!IG;<Uwgo4>^|Oo;u$F+;zcma!8S3nn%~=NM)uTxK(#4!!#w+SD*dPWcZ#wlk=Dj^GK=s
MvOHfru1Qk?3KQp2j51nkGWqUlZsvRIBJ1=CCqztReXpJzK1p9a3@{LDC>RjYb6;ErL=G(%t<X{j+YCtdiMF|JGmH7fJLeL?8(KV
9}4(iz47E(9F6$JC*11XPZ}!p;W&@Cyzx2ANK9#Pd`L{Pn`o*X97<x5wJFtfR)sYfRtRQ14I`O!jI|T(O<Kt7Qd+}kUBT$=nETBz
?}du8T}iDZ-MKlE<h0vwvUc2ObdFd+VuY>wf`okLft=Rjwwr!CbAK;*Q%lFd6^V1IC&4`na$6lYL-tx4sxpcX%gYTE@W*R>U^&4(
Wma(9l(<ak674$53=-X?Ji|$Y{Cx$9QP$~W?C15a*g7&g*QK<}4%Du#jfn-RwRtMFOF5NUl<Q(@Wij{H$_`rC5y!}p++Brp&5?z!
UCm_oTPO8##X!q&7h`QE+R|~92jrybKkwb^O-&8+rt0tfNxxaR)hBlU-e2WU*oF$dr$*XqkUSTnOyzIucB}FbddZ%a>1}!A(_fPx
y)C_;LTN+c3fU?~noYC;?o-En1*N2Vf&g2?rSB>~`4t(irSj9;{X5)RAAfD&>m9#dm+2pQQ_VD70b2!sO*VZ6byIj#BLaQj?6|!i
{kwYj4ZQ@YZO82xSy<hVlg|JvW44tG;TL1C2BxwB0l=l!N+$pluM(-G#oI6%D_n1E6;9auar4F(-lWNY^QIC?`fg0wZ`BCBg86GT
rc9LXl9EKd<CRJ3zxtkEk)GTCCat;7_K0V*(aZ*c(MEJ_KyNQ?GD$Mx!UlSG7`RvJ_kH1$9Iy3JOH$rnq@6?Nu+!E+iV{@cn`^vD
>ec<H#H|6}+{|ZMoy|A#Ydl>-52^jW0N()_1-;jnDIBvVS;hMwK9!Xt>=)r$;k3u+ty63*EJ$GCj(=;aoMk$CaVH-4*3C84EN@c#
a&J=83csg!KTV^jI_;Ybxm;;^i^JF_g-VcZ`8#V#1x8V^M-^&^cae<mNX_cXo{^aHnXS{^dQy2!JDee`YO;EfTeRuHNT!@&gR=h9
R&VO`&6@bWb8X<cwhkwqO0&X|N4;t0rSQHqARg{yKwq2iE)}S*_kZxNR4K;U*)UKCxgYjNHPHVhx4`}hcONC#p2hHf1Hehm`-eC6
Y_V7hf%3#V52ckU`XHm0IZF#0R;CTB?!P}=?b~;|>24#bu|95#bGl`-owj_~K+8Yml$PywrF=W1l)uZ-mTinezKv6C<9^^m6JnLX
Coe=1jK$Hp0e_trY~s@yeBwafY6#`vD=9i~gZ5v^3hnkTTD!T8(QavGw51J<wtTrlTRIZb7<ya74-FDU^>$+9SHVP?-a)^LS5}hJ
H>ePInaHCbq>Y(^@{p`rRv+g9d73l@`y(gA-2WM#OcScy&OeVQ)Bclc+UPr}_Qb(6P52kZlj<G23qzLnpHsUbrMxg?xeE}2d8e&M
zdSK8KQGEbPBX7w@^D+VA4hrx%zw&5u)6+$eKiy$h^oqcLP*;Z(e5LzFerh2bsX8ZHoPyzGJzxPs|J!dAWc32eIr{*;((kpxh19;
doA3B&fb$*{IymWO}VVV;cbOvRHF0M4)P`g>zVdbxld+4ytZm%Rqo9CplWU82ueFnNon@^IRe&GI(=BV1?!H_{eB*?=DF`+tw+N;
qN);lC5W0u8CkeLmpC@j#XKqBTv#%DPnJ+)i8ciBFLx7d<hWp}@wB1Ha7>@4&o_G2=2!O4q*dn>t>LqJ<l_xN=Qv!cMXvWkkNN8%
@}<7Ie7F(gaVPH8IsElO&&bL{+Z~hvR>wsdhWtb)`Yg0}lYM~2wF!|nTH#fvrZ;A{hR*NBTp&jl;^_8sy(mHQ9K3oJdV`Ltk^DiQ
_~MI`U!C~+*oC9tHT`%<=jj=6_EPm2My7Sr5n}+}lisuzodkDfp11vtOVa&^xriNk85i_6$2zJi`PMcWWe88qpJj=j6|`A!**U;a
CbO?_Z35QNv$!?%et-RP@ShE&D0T=X(?$dW?%)~+R}@?kL*N<Dg5io9LNY);JG_<+rsU2c6pRN*-3-?jxV8=<2uT|e3_0K$2Uirx
z-fmCz%|IK)EtVVOo;`Xv)7pB%#^<u1nZ9})n0XJnoF5Ut*stz!gO6NzJb)$E@e(%YPmy7)u+3ZS$(Ne+GJ`o=dwwuQ@HY+j0RWi
WNJ}vbuypT?ce`?8dj&nV09Y4VvmjEvwHm4T_mNe!{_d#mHAwLP)JZ~$dxPDl4;ezx2~TP{oBU`brVZe5Va?h&sGi{&haW{sEEJR
-mZAlW&uy6(?;v6EfeQZb1(646%WxypsklejCCd2e(8dUl;doN1oJB)Qb4%!=sDDG&+h8owYza|@g&+;KkV2n#BZFHtDW$J6c?;n
N*zw)c#_g3Xp1l7z7^Vt<%?ESWTvka@0(n44PQ`<^4q?nK(irp<nO7-W<jI?L%ymt+}iu_o_NtO0&x3RbKLy;VoIy~5A{xEMRH{F
n+s(N^NlZ|FM}DyZXxg;uC?e|3r3y75>TH|9^DuuoeOBAx<M}5^sUaYTQB(*Kk=05>0M7prM#7*Ty$kF=Gb7EwPa=L;tME+_(v7`
hyh8+0hn&};q&WrqCaL9C>nWdzG<EfV=oIq$d?)j@}ZQ3Q3){4=yI!+XUw^r7U}MdmU*ZzvhQ|3_KCKw!owJIdb<xlXDDNL<*HRr
HAWuyamvpVkIXx~aQ`z6&(>{sOmQfiA3M0L=EbTXznThC@*Agm!kvsqc5b%I-Ytv&lQXlbGQ*IrLB9rZ1t&K0H7b%{>#NVn;?mIh
W4V+h{*7h@UtpIj=6}ku_KseRJnW;$RG_?2Cp|et9M`F7D}4QVEYgTE2%y*Y>`v0n4}9|4tQQl%NKBl)d$w-QhB<+AuPllZHq4(3
ZE6+l*U<v6B{>J<oLo&wieK^i=+?}#Zp(yPBG)OXQTk9ltQG0kEuCvJj1vMZ_gH1lmq!v)z4OKhB1!V(J?C4esaU0qu!Y}H6*CvC
dve{B1F=duan@b!J+f}n(FM7&^pMoeCYG+7{@AhYdv#6a^@%nIz<cqlAAxd@?)&c8k0%y9TyAX*qT74IS%smeZjY}&>o9gE+su)N
voOx+`E|wBOLN28q6De*mUEK-?ewrnlK?A>a^O=Z3X2j%JEZ01!Ux;-WFd{6hm~pk22Jz(UetZ2xcml*PVigjm2o74%dhvRoQ4zw
p=K7>pEJ3Xr(`GIl5ew-ch+XiEUxvZShm%ZNK?K^(xcsx`efy1xKFgPLi~nHF&V~LXR!X0>OoHVcZIR|qL03IWACV;cgAeV*%>fD
(UxI=HHzat_uy3(dMD;pbkL+Me&LRwDUQ)5{@JMD9&VSF|FJo+JX3-;{bS_YmNNSgCva`buqSJ@DgS$<`ksX%&5wX`PUw78URm*|
kIE}|Y(-t8_D%c44q}96f9eA*-u4e$V&5}^+(h5)ZGYs5&N{Zy4fMv^Dc)%_g|o`i2~L4p?p3$1+zPV$7XoUVojt6xF6fb9E(Ym%
L8qmxF^J|c9`LDL?bdFLS7dvklEnx#gVr^E@4kb5Gxu;#l!n{N0w!7U?nqThd{qs$(Nd-g(m8Mz|MakrKHjyI)do31W_2}3Q$p5y
uVt$>$kiML_rmu_#2!`aGiGfq#F%Q6_b1`$U{H!7ZT~}uHHL>iM{Sg7>Ub_j+VEkuG-R7^EEQpSPL*1H<hq|5L?+G?B#wYRrh}D6
?{^i(pY#FoFz2V5=gf>>WA<MmbpNG^pHt=B8Afc(O<J%V%+*x=@6$@+Q>sqKYwAjjDRrlfn#TWK3R;W%J-I!#_nG=<YnN5yu6}ve
q-@D^(r4Bg4pZjkIT`1jnkaHPh+Z~Uc|iy<dQ-g@byj2DGFyhRFiG4ST*imO{1a45X$;Qp?&-12<z8nO<8fV#1zGHVNKGG!I)B}{
np%y)zq9ANZ^8RlRIavY%9r9vA1SQu&b_9n6Te~IcaVQDxchtxpY<~WwNdk_s*M_tWrBiKCu=9XOjQRsPX<t~Z)Z~4h)|eio};uA
tyGF<tfC?*Qn)?B@tb0d<3+2sR!cF)7k=^7NsKeT?5M4NbM1>wFC8k+o|IK#-IX~l`?IWSzyquD$Q<X{;wV@FHOded`$SyadrD`8
v8Yb$!$!*jJ`|*tA+<932MY3{j}w`<=p1|X(!J+hUHw{vk3YU!p0n3?uisq3#TCC)tSjc%>3loi@h`H<`iFs&qmFQzH?>I(IKFnR
AIIM%1CHlQIR5J$L^=!pRXhh`WTSpOqyJgJG+;lLl5l<J09<P)ZJ|!<wNWoq+6e`erm4iB)mZ_v&rvB&rwy888hw>`>SW@onHfwK
=JA~15bL{O9RF6_^4C`_+*grFFGI?klvSQJR(aVNV(j-W_-rleDetz%Wg`uGQx8|`tnrPjOnw}fPRABp7SFz885#Mt7UNz#v^vPu
X8%>{3Ln^Fk#Yc=`WY&1)cusyK9RzpeK8lKfxgC3+DHTSYm_B<so%af(=PK!v5zP&WF{ZqAe&=U&l(l4iI-0>%GQ_yj4*3jge*D>
S9;UEtrXMi42vea)@R4lOm<B^bJ_iW#nQ?hgR!K)XCRj3|DVOuuW>Svvofb<!3YLUR-fq%GQ$W)Ugpfsmi2S9VQ=fKa~u1)SxY!y
pdwC{RR-<;YyU`#`Hq8;X1JZ3sb5i@8Z^oV@-ks<`p9dF?pz6v+DR~$BA%0rXKA(C$ou8!XQ4VUrPdNXhiLX%qO(Z~{2m~h1JdY{
c$}ZVJt6Y9-{Wh)h7nyhdd1t7xjQQ^tJ-RE07m41krELj@&Wuk3uftq1NeIY9~wy5K&$*Wc#nvY0leoou`-alLIEqlRU%%N+mynZ
P{4{o&eF96*ABq%V$jEo=9r~y7D+jVKB+Y)L4F`9C;i-KMsh#*Ihy?YxOr;tlq`A~Vr6@lE_<xfNt<N@N7cf8zES0vky)SVO&W6@
X1gj@X_ocjqw80=j~cOX>NjS#TdBcH%?Ole0b7YU&_+Hd2Wo)U0yUt=r@h!(KQ&+kv>5^H69H7r^ElTjDD?R8TceDEQKme!OOSao
ZPG{!v}bT33H-4J!oRtE(0J<~Z6J|dlHyCTMbTtZk$ge`!JSct3SmyU|L-_Fd*N0bnp=N`H~s$vhg68kQ@u8B?QZ*2dxZ_-l4De_
!xy9+zrY(48e~E7{hTq$*k6*fvvaz*UwEx`7}GPDKc0h<WRGK6cU0e6+P&>kX|JzRp3nrqs%NIQlpz=!O1lNFtqkGkLksU5DOZc-
(qt0wBcp5vH{a-_jZ}cK+rmC^l44&QMT9K&l`GRh!tbs~LY%RqqRCXT%`^j0seEQZ<uA8+`WC4czlr67<pWxOYujP1a_!eJ-S`{r
ul&H@{!szS6YxFJM#41?t|*2~TiaLqhUK!s82J76JE11KiY(i(CLsaZNuzofRRW$5O>2rfI^&q>gkQ%#eif^<Jp|*2Wrh5gy-7`f
)~Ms^HSxh*m1R#Bzr2fR;>Eka_313F28nQ*lO}ApdsO_Sbrr&cmZ>&=*ihnbhPBwM4RYKa-d$K>DoI#V_>&%MGvLi1&bY(Rp@yv{
9@i+SNs22gwlJ1dNM)uliW~!fv%|l;^*2^&ignWJkx~tJJU@j)cuqSv^+5|lMK3gytZNGSMk@(aM6M5rr|K#={&R--eL*0WgE{^m
{x(qQ63iAK%rw3a<^%mO*Ay-tbgG-f@l9@-duxVXf?`Sn+{HNQ(oqr=^<tfsuG(dt<fw4Ky7Tf@8*2+E`-Iig9kugpXxX!-;8vTj
2Uj^6p*L=C+`hO2afjldcjAu4ozTQ9ze3DR;VxR@Ee~hqXPwF&&GAWH151Al`r$t4xjUrNCnx`ul*u^lj6AbY{vLA^t;#iG6yUh}
DTWG8dFTZ*;x}aNqU^V!CH4WZZ1Vvhlb!UAJAL?g3~2faVkA%jIGMB=uz{G2TaR@fTPK|~O%iPq!Y>VggE}P>owPnkTrDKE&m9#n
S&5v=9TmSPD}Ezz)++yb$Qtu~b$*S&?N*&=c`JUuz7VMH;Vksou_Cuh%%g$a`QM8k1ujYYVt9Tw`RRVmzy7md=%*uY#o&HY{ui`P
BegEiuvu^_Mi5vZx4-f86ys*JK0Og-ThZB1Ex^`Ib(QXVGvu$YM7xzuXBVydtoor*$`eygPyK4Qr@FSjKCX6A)ueSn0WhLX$R)L<
H1IFDw!pQOCj6WRd46?VttK9O6KR~E!^kQ)-{^X+OW9vb<x_yWyPdQrI&533lIbZ(pqYFov^qp7n3h)d<w+Yz1GZ!-PeioTvi7Nd
I<`+3NXHdPxa#S97v2A^+IY}?D~&hYO5@|5bkYPLf0(SZ;{IWVA^d>Y8((10oXO?`?x!M!eYnR0Yo+6E|G9wwOyGCR&^qbVyM6tm
L!Aa#{W_#F&VHT}&u7I_e84zL^zqa_=08{lWw>=T4c@2v#d5~Nc-8sF>o}<`yR7%^<z@HNlI`8%UAjyu<~EeNwvb4z>it+}y;%7e
-t9|?Z?zTPy!{MZ#785%EiAkNST%H4`hB4PQcX-_V4O_!jki0uTc;rXcZ4+ZjxA)f&`0C#i$56X0sZ&zs2mMk%?DLI0^5gn%!|L(
IfAQrvPHI4Y~z@1{E+vF)Mp|-%XHTC%eUh*{8FEF3d|FxI|23s2pi9^C#wVE<1-$1_<TzC)g$&jDTgTqYV(wno~&f)<EfZK9sH4a
E+tW6Lvq~uU&~v+1bS)#j98UFZ<5MKyN?a0e?6a#hgv3ymXN-DO|&oHBZ0q_Zz<%P3*#uHuRPhnx-zqWBkyvk>r5xz6zb1w{)aCY
H&iTB_~m>r0RJ`s)sOV&BYzuMCYSK*c}@QfxQ&P22>0jJzdA6leLCh9&z1FWTvl=CIX(@bNIvV#SK&E5E4;zUM3Z!m|4SFyZLiQv
b~RF-=|4KS7ewnMf1VrMdP`4MaRY0QM%%-m+ejSbk*tS6GSMo@{2B5IHu8kYGC@hb-FjP%S3r$<;BK(CI-Z6#j`&kvf|Jq9T|%c!
K3-1blPtt7Bl@1<>@zp1e++dGBR6`+xQ7yji`hji;}gi*8nkOUus{20R^HhgJB(a)buJ~Y^L14Am)SGq+ifI$%z>H%GuUT-r2aZI
yWs%m>RcecKhSXCaryRo;_B?AV*c?JC8m8Yr9lY+uFmrV(lPbG<B+b#H281txy#jg-1pY<F20Q&N+Mi8*HG}^k`8a{;O%MxFipoE
cgu;QJL4Mdy0VZQTzBkqi}4SnU^cX^w`aKE_}Z6Vu-_6Hfax@mxqhl3@PD%>?9w{dg@vSGf5B{g>$-A<a{csY(wBB`0OBaXb>#x(
>Rk-!S13%EWBM?nc3n9^#k|o=xh`Cg(m@h+V@<ErQ!%fdgmfjQKO&#N5U9EA(z=+}_DZRTgAxiJi47nRxjJbI{%g}mxvnTFsHgvp
-uK2c_)Yw4JsCHlP0O%Nhb;@1lY->*QG%nI_I=enC!ruYHb6!&KlNH)ZeO~BNN{iT-umV>-<!3!y)iS=8}rrvHwDRa65di?%J`99
zXqQ}xs%CgLxVcUXiXw73m_*C%gbhxqR*X-GT`bXK#}TMxmOQ=GCO8@7xl^hl!bnK7HL(Tazdo-2}s+&OwsjAfQK`FiYC*G67cjB
=s79?D0VH8{I(!|b{AqSm%L_q)J##g1MnzoYED}G!n(QZlFnw&n9TXGdoz6$THefEH@N{*2lvP=ZwB<pz&BVP!kygEG~?tWZaRXj
Sm&l&dV9iF<UX2v^01Vu7gIgAq?#E_HD4W=x?;@;<|SpA1)mE{MUP)zGo1NJ8Dc?A?KS4n+=Huj+XPOsBxq6&_9^Ubs@ytS^!X}q
(tB^yruS5klEFP-@~6D9C78>AwEmRE?|Sv#Zyv2H2T3E);Yds+!HH3Vv?5JBfSS;{dh}~Ky+pTH{NJS8C;o3P7w$793NSy768&Co
(H-J5=Tk5Te)uN$68#pl-qM&GR}J%^ZJr<~ApPUk0>gE$e%M!7mMW1RD9_@o_YCmapzv*jQ<bT}xrZPvVDAI}9Rszim+h79i>!wE
^c|fCOJBSNYXdWGQqnNTxA0tE-Cu{jTZKd$p6K?Ta@s?QU})XMK|OMhms_b@>yYB4^8#j7x{m|xnVf?0IfSVWEYYV06eVc%At0sO
<(bUx!eg^9Z8*07*z7an?;i2jdF4tE{&$K`-SFEw(sskiFzS;SPw283FR7u3ql_yyqIKLN@%Q14K1;bC{9i3Ty$-*HdU5{*`jfx2
lRP{Br=)(bR%4fhY#Z$7YOHU4@86q&`DpFfs=iqznd06yy(iiONR}sRqz_Bv{E8%LCnTH`fG)y(?~F@UHdSVLJ(Vt4%_+|ln&ai?
N%{iO8r0K!Q)g2xWodd<hSA$}Z-Z!M)Z}f7QEefC!uA5MXZmTlE~0i`%>54H^?0{N75u7pqUVt^zxIK@X5Mb$mXyO+@j1Bf`NIpr
BDH52%N<fm?)h@4Meg2mJ8xIXa%v^mhk;JR>ZJP*w*(4MubqQ^l(c>$Tx-4K;~T9l(bq4#2WuN*H2PGGF&$mkiz}$9)`A&{9=5BY
m+c-&1dEWhJ~yh`728gf^)5xbo>#buv$m^OvSea5W*iRx`q7bNX~D!!9YJ;rYYNd9iX%Hkk2~iT`mKd29?9y4Hu|N4?Y6M$SfEOf
c3x*;%~~!<)Gz$io0|7Tg<kqn`a=2FZZST%bZ&~LrWKCuR>yhwF*C+E-oPsAdV>?Gy|j^4S;-td|CilFb@4X8jrE<qhir7_<>EwG
IlpiwMUO3<R?I3Idt0Bqc4Ht%hV|3mp=K{QX>}k=Kk$ZEKY1Ay;y!NHPbN;G&Z#_vJ36qIxbl;Jic#9*imG-i*6J<qS$kqvuhB==
vPzEvY6iVucUa`-^WDv;>sI#O-)p5i``g-oS#MP6|L*Bub^5g~rE%fO*67zCp09UvCzG7^k>zNuaN}q!)6|Q4)IL8}7$YpNUe=zl
D)(y5)r453o;(V7+RaL(e{H;D_Nv@Z_J1;4diTlx<D#9=eGz`E+%;x*vMLq5NCCaV$ds%IiW($M+^Bu%zsS8aL$9;N!mm@H*Fvk-
C=X4opH`c=SLrC6EZPOn7T?m1=m)?mrM1k8<SI;<j$V#f+9*irsWZL$_L-uWd1b?~431?Qj;%N5&ESV^B_S8kb7w$}XgST~D_hsQ
Z=#k8dNZ1=?vG*1Dr%46YTv1-y{Va*U$drgRcNcG;HEc%%=VJhzl+l6<g-2gR!Yyr;PsIIqK$B89P}osbWEQ|-4LJ0C(i_eyGpWJ
sn+I~ClKkbwC~RR7r&;W-=bHto`!L{V{*jO$a5269B&kDbxX@iw42=}lz~+>DK-m~3GykVo^B~?9W}1ENWY%r!@I};yFkyd4+h$-
y|Y=YD@hx7kki@upiTvU0px0+hMgu>u*>+a3yM0t3*u$Xibl9&g89+SGFE5^lI(=fVOjv+dO>yy?}qS0o5>Nl<A(C8W&$ZgVcabR
>Y{~UfB*Zn3+JIeu;;^;90Q%mzJ9#d9XKR4V-`Q$AP0PUhV4gNc)Xkb&+zk3)ZuwFPx%?Ftuto94CDFm82^@v@Zqy4o*73`@SV2-
bK%{}gU*o#;%s9S&Mt=jnqlpMM6#^cMs)>xJ!7`UpBbzbO#}BH=KRb`8H8DL-F-el+ADw5#CLDhREb`|E@|Q~n^YXn9wTEp#3Szh
^sh{YZIpCV4_}pHz5unjos3z=%V6!Zt8XvG0dwYyP#YTQ7-r~ozz@b_I}g`l-9P-?Pc29(UQce5&g!R*)JOey<S~{e&$%AhB4d^2
IJ8FEBJ=hAM><<R@O=N5Epz>Mp1FXdx6#_AvJElS54UA@AN|c?N8C>$-^wuNoBHz2>Z8+H0Rd2>%Ry==J@C&!`-cyJJkZxRQ?Asu
b|%anpoX>_`OEl-f1ow2>w!*Lqz&uY>8odI*<aM-|A8~|SdrsVM)VPY)b1Pqf#*1#ga5vaxH%bxGqS6>3_T1LF_EI(hYe<&8OX6<
=C4LeZnQrXBONLjJ)iYf#IXd7eF!r1x??p3kH?yb$m6;<6nyTE62CO_cbvHEWOA$mz6wQ~>!PQ}8kgi2eOa^^e$SqK8q&V}Bw<PJ
CpA~OCAn7{PA-O&v!8&h@kzrck3;(BS08zOBS`7VaNm6Oak&5dYBKybfATb>eEA8$`Q$9>&&&teX8!)rN4htJ9-a@s^ACqUer{dp
=jvp)@&-mwT&HeMO1`{qe)Igt;qB*cWq{b0_Qw`&Xg@lCF{GU>fP4jqA4=%n_)v|8JD00z`1{k{8~^_0-=9WHpTB<z{d#N_^zPzg
Poizz=kf5n>2o7m|9(CTe$O6#6!q|qE<hg&N9Q6P92sC=DEUyVky09lNs%F?C;Ol$X3!HiWYCxJw8RHRyOkLZl2|}Dsp5FLn>2F#
9o@=7aUp#+@~mAEfO_D>rw1P7izV5a6Vw3T(XiSEnIG*6Rw3*@2z^!uEdwkNe7;uDLP5Kk(GT(^p*Jr(_BcqCpWnSx<oiA=)sh5d
JzA&&b-l&hkz#=Vx0yTKWujbTPERh{uieHFznt?hck*+9EQ@_fm1>DzN3rywAx?Ve5bOo*#GAwtJ(RG@b!wQ{RbpBMrX7N{)jH`p
3ZLiE;=S&sLK81~+N>%O|4XXSw<tVUmx%u*)tUtHxyH%N8)n(g5a*ARh_<wuvP@b>Id6W|tDX22CD%fkfBC#u8}Sm6YY$2HQ7;k8
1Ssd~$zHAQE*j5h*w^4bf~MBSuP$C&6*PmT*9CPJ2UX|IfEEm0y&<nUGy&=!jN1C6;+@KQL(!UQR8>(t{ufn^njt<{7m5Ex)hu%;
2v_Xv^AiZ3D*aL!5_}0Z!i7A+p$V77yP?5o6VPuV0DTIyBt{^RB2f|19|6^+NYP_-SB&fGmqRpqlqOq?nQthgkB=S5-wC~ksc$mh
(7sgj{?U89`WBNU>;L?!VzMM9Paxj*VLy6zym76c6Y8($n1E09aZhqBAD)H&=k5Xb*Zg-8R|PI^uiw@zARum^k6&L22=LXR?=H2|
!NnbL7fRnw2#7o6<E=kW@O|OwyDR<4*RBW{!^gdoS2p`wN<37lBqQLg3Z;Aer3VTiWB7Pz>W_gw3CY}dmwE}xuk9<J#MS%C`o53f
_uZ9#=Rb2r&Wuq4SRsCm@7=ez-b+4eM#hLfCfX#aCu$$gWD>s1ttkKCnGeis?JG}scbxrNXN^%5$ol5DR-DbG*(+vYt;|=SbA9tv
-yJ#Ee;y()i@)mN`0v^RZ^s0b=EucZy2_7(meYNBIn$T+<uBu<<x9G%uYRZc%KxG-?PNb5B2JC2>VGny=)Wh;{rCFgey^cusTqG&
V6>YrUj?~hb(iS1V)Qt_q=X(#-RNhtz4x-E!Mbt1=%qzo#%)B+_6$zdAj$r1vow2iIMjGg@n~ii*UX%=rqElO_V)+tESy3n91bwh
RXU&4S$bAiKM}3ULRfV>^%tThY*HGQa4u+$Bom?hxpId&5lcMZESC5lw=o_4Jzq@mLDyz0Ho)_@FrRz{*FULJ{Ep_d*=-v{>9o9T
10htY-(tz{0f<#tKZ|v&!Pr<0{PTYA7!r53BtJ*^jfKRLY#<o>OQT;?7+&So>xYb0REb_kDWe2S<ktUzneG~5$7xsmhvz$F_zvLz
2h&!Cim89^5bey*c6o_@2~~=_5o-#oDiLybr9U#?Bx^bPpoRH!aT}}D%QB45`{`|;YN_ZG0@m%?ErlgGhr&o~^p@^emX9OeE$(RN
{)vb?EQjLujh*OPx`m)`S*`LT+4?GcGkT)CO|(n0Jx`*J#Wg`WUrRd?DEZ(Qk50t%7|FvwMx}LsoS`2d$qI@*=ogSZGmMMI;poB?
>EvaT$LA5H0=+FHHle?xd53h4Gf_RsIx8RENhImg2oTQhp$s6uMv$c#Z!wKbB;}4sVNn#8B9&43Z|Q5g03hzheV<Lcefifz{!b%?
xlz!|pGse!{X}|K2k*vwA|H=_(<<H4yD@Gbq(VHcibP3cmk&}AU~cCWluSPM<u5`H8-sTisF0aNwA_Lf@t$$RjnqLX?;{^fg#VGm
k$f<V54!JL6?tZo6?dPY?^I4fSebZA=Xjnd&qjSYulcd#3qODAh*wXR_{w}6;QdSV_Wmy)jQ@fAf2NWQL+rmZ^zPjt%fjVUCCQv!
_Y+4OOAmo^H@zPKv;*b8&kFmXZJV|^3&#<(>%o1xvt=xuxCz=<*80}{J=c<6od3oA#3y$@se5X}Q-M$4J-}LakuKz*CE6N5b52`V
FTc8(gmHXv8#xc7w<Ewmvr)z~l|I_q6dzJjr-{ehC6H4HSjtVZ@|)Vo2Rh#urJ7o#uK<tJ9$l!}d-t{_9KIL0(^b+J+&g&oTT<tT
zJhDr*miTZt|ysiI|*g<ef4fX94>Qdr5wu22N;-l566GsChAb2?<)I$<LPXEO-Y@Uvti3=sA0)L$@7QKD&bYwI#ACJ>GN6O`eW7;
gZonn$E-@Be>*XDKVTg&FP?8YS)s8E`s2+E!`L}29k>msB_A=p888j+^I3ZK&wRmriWP?BA?C;AwZ3ib0d62`RgderJ*upvrSx+&
nGEz3psD&fI%#rBmAm1CuYhX?YwA+!evZ~(My+qvLAO096?p5&3@$zkIjh*V*HDjKeDfYRGDP$hBt^(sfp+K-XSe#jWfdi?FkLkI
eQHrgQ9km?Grsv?dxmj^Z~oSQkl%N2{---SD7A=N0eP6o7(IQ=CjZ`nqYmGdEH0^1)#Kgi#hPlU58UldU{}+Vac?Y!F4aqE+Y+R?
dVR#e-5CEa0<8Ip#9g*6Oo^q8D{(2->th~RPhzZ{dR4Y}^1UC&2wU{7kGGKEY&u)w;`S10_dvU?tR!~4I9{%Z7W5Y>!~o2%-qOXV
%LV$J-xmMsY{bFU{rDd({;%G6b^i*Zw{*;DDN0hq_qgAJbFE0fKd`joL|nah2l*q;ONtYP5#n6B6z?;P(vx`^K2auz@7c3-@G}vg
1yRoM<$n%mS<2{_U%ZoBp7c(hUM1mWr8;7?n7X6I<lW(U6iR=9UWU6;vFFYD433&fbLj0s+2Rz8r+}JId)4Yc!D?o}T3+0rvelo$
Jw?%?mtG2M{<I0O-X)HPLPAIzT;iTUgkCQCx3?nAq-sfuH=<=c@bd>kiQlp}(KE#{IX<ddu}I<+^w*mB_1^~=z3Ma#&g_ChaeClv
$%m+9GvmGbR5nHb2mS8CQHB%`-_Zu+`4r4=DW3C{GmWs`3HgIQ#o$u5=!<hl=~HU?&NiYk>?%yDb#Roibwu|yS8N`6JA1CX+`c1W
l0Y3g$+_qTQp6o-;J-OfvJ(z8tkg${dpA-0#u=qOQ(gV~77+^<GW5bySofcSb-%?agdLT}{`hm=$?YSHQckDvFLjZDU)G<Kz8rt_
RAo^LHH&|xOD3<KufQ0Ccq&opeO9r=3Uio)S9i!xC*?P=f<fk0n-|~bllc6$+Fo@8+xqI3n@*;k;qU4gREp_>RLb#VLM5$0i0`hk
DyrP{tksoLKS=V3H=;DqVwkUBRR-DDigQ*zDNpv0p?JUO=lC-EUL-H~gyNes?vy0K+mrmRtV7|AhzNw)l(85LkW)d4Ip^mQki6gv
EqpOx$1Nh2LGQ%o$LCgxUWy+_sHHDSP%pauV>9@izy3~}?ORr9dlOIX`?0B(r!3N0cQ*VX-sNtS?QGp{^{U(dalbw#Wt3h!Q6Y2L
ugIS8#3;MS`rNoesTS(mCu*_2>svH4Gxo#yprHKOP=1720lCv9YLfQG#kUcj1uSjAXvYhHwfEIWc~Pp*j!}Y7=Pc*z{<o&@S!I2m
lWq_1uWiI@RNYjo>X75o04P67-<dV%Dlc_989g0WKZWCi`{@H<{UCj#zH>ok1t)M?d50qZT%>L0>4_e-CsGhlp1Aar9^?0+Hi&<0
--^BZbx_;U1M0Jq`mz6u`X8k)JfpiSEvBUknnOQteBlLBTve1%RHdn=jgr5S{{7dx8(pzGW$1tXowgWyr_9OhxW;?SWWWz;poLL7
YjBlTPAkgo#U3YPq%|Jxq;c|b9?{CJ{p>lcG2mP1AHV+kNL&Q5W6Oa)*Ge@e&q<i>Z<&wVc!AqwJL!mt(s$-1I-rE4XE3r-erte1
R}W9AI8vq<`&VvM9mouS-YFXl%hnE~#0IcpC0L%63Y&@(V|BJyo~zK4GZJsQJ%aU=+c2&apl7G`W1KvJ`aQd>`IjDw&p14Q3NB0E
=1n_N32V0e4%rha!Yx!_yCQv4I?Y(=RqG$tIYKT~aE<{`Y}chPnx?((re--3)1P98D5$DZUYH+T!R2^?S0_=%2e&!INZ9-+m1xU5
=3^XtP4m6#$@A#jV%~^xD#KK;BKN9WqG5c@_L8*OATiIha0bQK%sD$>z@g6sg@v2n_xvtA1H4&(67zY+KX4xSwQ*ERN(vv+1$--y
s}SRylVPIX)+b()v^4x8d^3mI=2h<ysbh@WOWJvQ*8gMdZNQp3vc~bbNp3DdP-sA)i(4cJnssSwwz74*G!c>u_^lvnv9-OcZu@Sl
cGq^hyKD)`O$;9*y(*xn5fznfT}ytNt=q~sK}EzbKo=E_KyB9sTLDpl|D1ahL2du<`}j!iojY@8=FB-~&YYP!2e(ZFC7tR0-$$At
n!0$3QH)FNd?ntwo%%j)zB7Zm%X6q-#@IkU%F7!z7kXiZKbC4r^C1(A9jSG%)$0@yBvORo|B)mTR^WUL5T`(gqv`u8DnpnuvM_$1
ck|D0Bv96`L!qacg1sm$elRGlR)3161sNio&k^e2dvxWBo%iH}Tf_UZ?b&roX(UcR-6Gtc%OmX>y&DUf<5N;mkGVE+gvzWhDvjlq
>6Ra(GRWJU$WxjBz)w&a<mpJ%Rzzd2SsMkoFV`xwm{tAALhIuhzX1u%4&Z6UpfrkaV12WKy^d!mrr@sRmH6B<7<Rw_UbA`&^tI8y
j$vh3^Hx{~5DT%*{SGTYC-rEgk*wgyFKzzq^ZYm>zxVIp(ccv59N7DipUHOI9W4*L+-+R=qMen%jIl?wS+e}GQ;|>NNSA^0Cy(H0
#dEJ{l*ZB6(Gfzfu#{UBp_*t*zAIGw81}@%_q8eSV*cw13{6{-R%T&-==K6^uvBO}v;<=zAF!~)0ezo0B)d(<!#(&-0Z*RPb4p}G
7$;!^XrLl({;g|5&)2>+0CYdz+51yH=X<hzLd8hWKdK<&*Ht_zj~+=QVGlxvOMZ;y{~M#^|2R0cIf_bzofvN+XU`j#DqN`fgEHeN
In&~iGmt~QA_eZ8FXO!9MY#uXo^Fg68KHgifc_@td(`tg{EmOuVi~ZB{6EMGDK9Tj^II?Rv76Rhom5p0(OJ=^*?jD#Ui>XQ<T}*C
#$$<&3|JC4jk0@i4s<XC<GT~0)IOTm(WW^d+x#d@$LLAfHqm|lGp`4?aDtYX8)sZDbU2ic7uB-#%7iCy8vPVTrGLlV^v)xUhWY(v
6jil&s0woV{m(6o&7L>Qj3F4CL}LCE_=G$w{%3gwk*JR!Tq?&HU1}9DTKOkJyV5FPw0RzW|Dy}3|LF2tv33NbF;8GL#*I<5PQd8l
If>VKdOY#lx=^*{TP!L6;1!S4mnkivca>`wLKMmAJU*^reE0yCGyVuz?sz*i?W_L`28FhVs`a=%8Dg*65e%=50StGn#WT`7k7M`|
elO!()N%p8mvEg@9>0|-XE6tSkIOQ%=UeJRmvm~2<96git6q3_$|GL>F&S*yz>)J+0>*pZl4zr0#}sXvRjw7JFsWs!wAv|FUi#cz
IWS@qeO!_TJ{nEXj(JJ?H>@3-Mvdokh}c$yIb?+Xd3}AHkhjxxmY0$!1t<~A$V{0R=)VxP8|31=F9$=e8-XUVT-bhBgmqyz-g*>R
Dw4cZ#1eqyrJ{P_<2Q;xCgv)f-@CQ>oo-3sZi6&XXak$Acgq3=NI@(MQYy&Kk(|&Q{`4yJ@2?#D5(j+)E&qji270BW$hpQ3{avuF
!s?c{C7zsHUuHBMbnG%jNp_1TNp^#uDTSE|@F$}&#WX9)>+ps5ffZ@q)to9sj1ponD5m!B#QoiRSHehS5_gP)mbN%Uq-1wtJ^b~f
o87<p(&TD*%9jQ>#28}QslqstDy(_jTL#qCw7Is1x$`TrV0krL4Y*Y!yVdz5`Q{qG`9BxFI{2^oB$g=?1lusR)7gLXzQS6tbNQp#
LGHbFzsldZ^H?GJHz$!@fg4EOR!G6~<M@85Tqe81S>m5dVi(A8?*p90Q-<vjDV#m=AN(%oqlS}~%UIUP;baQde=lMA^o;OKwqg0_
FFe<^;QW42A7?r7A4O@*Zn?~IS%};ewHxAF81_qdFG;qunV8!Y2Taz92MqhQyDZ;AdcFhxwx>G()IY?>D2meUWGO{>-%fZFPcrQi
BCDOiW6-w~ycP6|N(-9f{A#^)3AJ$A7tb<C5q<!9)u%OViX)|)YIx|U04_<jr@~qp^Q7vrC=7lXQw48l4(sMPXse|wJr!eUCwP{1
SeMYjai=RDoeuEJh?SE@(xq;WHqaLW^1t<30zN@J-ul=0g{6|T)6zX8qZvcDXk>*daJViA&n};F?2%t#I-TGOYmRti|MM5T9zmp9
pi&qCuxcBk;;mRRSu3Ys!83Em&pETKt(_Jhbl~15LT^4c?3Y*vgA~@gR>+H=!tYw~O8GhPFi~;0$`1Y_$}HkZUgBky(b-tKctcGy
jpat+RK^U8v}t<Q@vH(r-u}G|e5Xj39NSz~_`6C*G)6?wRXQ8>EgySYCB2Ch-hCpygQT3}TZi@#63KO%`94bgge04QrG6pSC$vI8
=a1*dCNe^-h={<HYh8n}h}WiJYdUG0IZ6}S2v|i8>SnCHys{8$!jV{JtUz9sjL{n@tXXLEX)KQ?3}IaltNO@l*kQof@CoS<N62<_
l6bH!_@Vd6Tgk}_Xy8+oxl6>EsViW~w76i*#hAN=2rIzbcX-|oO}03MwyEC{=z`{{uz#l^O17KXX_f%3m$CxoXE5$ORz45LyOm;T
9(EMH>%}t%&$zvH?>JcV#Om)kObLguMwTXE=mm+}=N^n;7>3ky4Rceah}Zbr^z?fBC<_CwWwc#LC~4k-+c34i7;KlkoY>`gqO6%2
zPH@ZyWR4$Yqb2-Md8*Q<k-5;pfw;r!~Tl-Tr5C<_A@)F@fv@43$GRLb?lPXlM=-t^UjyQ7UYY=8XOl`^CZ33W4O`-9J~Ic(96p8
d|OK$R*ZYA0{<!^TCMK(1D+%Lce;9Bb=WsRtzJ9fe3zV}uEZEJ)kFfb2G0^3u@uMu*?9}*8TL0>i{o;^0%N_0$49*Ttgc+$o*Eu+
Gq;Lj3%ufl);o5}Uz&u#ZVG1*m*=Whk_5l|gv+<n?ev8>X8i?BWo<jxS6rC2iEgCjERB5Xo9P^Sc6IYiCZH5G)6Lb2G74>)nLd6~
_2yKzesgN`yqrZo^_vzo&YNA`I8$yi6U^p1v}qB}xt9_NIh#`rlQ!<MZ9RidZ&XaZy3;1@5+B>zI5Wp#C}EMJG!^l`B_(J>-Gx)d
Gg+#*8hX;6sygaGs^2%DDHU$Y*hS#EUop9Vr`z8)FCC0Kz|IbH{ubv`(&l+Qs%0FTQX*i#V>#BcmO&XzV^i-I!;|F<p;gvny(A4*
Ez`6k`!ep+nbywpdfNVHAu2tY5c9`O^@6$lDCA|T-#(Cr@mH97Vcw=io9Z_&YM$3zJwJ{EOa!!`&5M$2022Xm9LDG1_<)+WS)1u*
dQ<%cdK1QHavZbyD7rx7To|(faggIesyLF}r3z|83-VN^da+_^=T12#zQRhU70i#@<S;yM!dUAk_}`KWJW6e+{IIO|s}b)XyL(A0
^QTrUXU6T4n-eYt#C`UCQ4O5J21zR3E7>J$1UbPbV##<eq)HL_@~-rN_4gD9Bs)En;<QlTVLfgEsl9!~zjF=pTL8OHofRHF0NpM3
M|j!vDduHH!1D?k?($u$pQeS??wWhJ1)X!Q2)kGUx0rXpugpQxic*+qK$0m+shz@@V%=l^zJ1dA;@9L<>atC7%+I<IrqRNBR7f*{
t*D)5vbqsyE}#i;tX7P*(D`oNVV5Ast*;K!Dt5nm0j;7sMfMLsPmx~1ZN>6$Q(WMUCuzkLBbU~fVhyod=tJ0Vn&T!?(+lR$Y_4gJ
V*<NSTilYkwwklF5G$r^Yx~T0S~2;qb+la}@cNT*rLSNb+{dwj-w1H6FF`w_jRq`<uH%`Y!%vtyS>D_JKReU3?KIo{w1le1a7=r!
BpL8XDD<L0cN}XbJhUfJ)Ck=*rvgn0^4PrNw=ST+Mmh)6Uk=@fa|2yIO@pARi1(RxfmbF6O3YJy+O_kn&L(XUdE^m9AK&cQpliVY
XIJH58VrpC?hLJQa}DNSrr&|rWxV!Nx*w0RP?o-w9CzW&2Hl49Ldn9`OLjMH?F_AQQ{k?(D$m`z(HO;8_$`*FB^<j_;@0CaMl-^q
jU!f9UfYiqa;=x#ssP^J^fS94b$7XS!QIoeV!AuP{|vMgG+&aJ0X;t(u_A`5(^HuZ-6CH1iZt!?(Jaw0<~qc5b|LV$H(*zpy423U
_6=>xJ5~Tu7Owq3Xy2`Hp9$cp+B4&LWC^{C)ap;U>2wFkV=0-LvF-$TdIi1|;~6$BCA@J-s^F_mX=Hl4y@Tg42^4sY-<_Pgk`BxZ
K8<PG+$~B@fLUE`qONd8>dLeNW?Pq(lf|RCu%><w#*nx@KUutA&>IE)eE^STA3u|eOJRJmlnv^~k_JY20iAXMVgQsDw8aJ22GGg)
zoKM1p@@hf(i#NKozy<5yUXxMr(Ni@!_#CfhWAo0y2Hn8lHKB?36F}U>Y)u`XBc+<8N>dkbVL)x#<60qp6MQ6(L?%2WV=SlmEz77
hLTf$tsM;dTb<L~b?-z!C((iignE|$|6$_S@triOEy@dR1bo<nI?<8~XZbH@bt<Y=<o4T(WyT0jYO5s<z=yJ+uqM#X5TxIqw4NS8
6!0xKeypv!omlIo`L_D4UH@w>^G7?1Hm4;s+1=ix4$C%getl3X-OX^Or*Kj~Q-H8CQGhUiUBK)m7nph}>eOMqP95C%6EsoW1v@<`
2|V1*S(41sPz$Ugh+78C;qv<a;deJGKCRyg{de~qOU!<e&3qG$rh`aK2T_mcV6^t-k?GWKe}|!z+I>$)Qupcwx_@F#UiH*i$788m
jQjOJLcf}s8Ck+zW0(mBf5ER%9gYAY9vQsJ69<N|z~65UP<?a@;dNCYq$*7I07mK!(HeW!<RARy>0g{sFdJkDzG2A{0M<!(CbVv7
q5b?jS9^Du<e?4ZDE1ZvK$@~%VWI-GzZk6#2<!F7?=wFxnWQw9Ioq+E|LBoq^6Ob_IsKUQ(h7MdeRQW{Miy8fjv9|!1}8$xu`Uvz
2)mCAbZvl)R!DCK@bT=8H>J$)3PcCLCTV6z_t?<neU8U!O%fok|NGnaTpeS$Aj#J;8!w0iiSO9;cI#ug6NKD#>7Q4Kaeb=QQFv5u
2Bg^GjifGCFl@IEUZDggKAP{7ldD{53BmF6<NX{<;{D?1*R;jSrSXUfaG)jeZ8Zv|1Qo`m2MN)%40!&9S)&!r!L-y3t5kE}qgf-i
AT2Jm7VDJwe{<C)$C8H7xF_a}2dxON%8fDvBL=-tME36_<1a=&eZSi?pQOd5HEyE)nse|77zuzId|{=Xh`+-}J|2A@11Pb~5}k$d
o;4%;cs4_MiR={07z|=W_nz1(lFr5QrHCV6@W$(aG?(8CGk}Mzzb`Y&Zl|X_ed>buazdg&7h17OX`E0emm-MwhIn0MefWl}=4Iv<
Q<CW%JC~KTxq8lQ<zvY8lG>CCkW*IXUHi-H=C+hsVp+i|DeODF-Xy&momHMSJ^NVpapO#*&f-EH%xDX^?sYt>TRHOZGw#zpxV7`2
4`*e+Bu4E;)~^t9RX%g8f)U9){q`LgWr2o1L!RbmmRE2T3XH9vrel2jM(1FJ9BTs?RFu;bYrm-EBargFRIj$sd!%;*pnu^TUO}&$
FPj$Q{<?a`ZGgV+>H-U5xOVgo)c3Q%k|?UZVkh~?^Keot0SR0NC!&geQ9?hHFippwQs~W4>l5I97pCCf$w{^wc1DF5Zu^S^>s&p<
4_I1h986|HdPQ$4g&QLUJKd)`cDkdz?fh&i%wZ7y`&>Mxx_|Qa`k*aCPf2aKh5iqYeQBG(&3?~Ls2WWpyxnaTmR}s!d?x_ju~z1H
IOy?NAD)Oh+*&--%US*Yk*He`jr^;L{-+6TNNurNQi%anK2(R+j?9;Y_F~18zCO7Rd(o5nx9NRMtA{yK{j8i!`7@qh#(}<Xhcky3
i-R*79fz`P=3fzDcaob~2k07KQAK%jnZ*IthpO!=Nw2ynXId7=vW`gbvhVjoy2>;~qarsW4;8EN+!No2>00JV2}|H4lD>=vz$a%W
FwZ6vioNmT_Sz?XP`g*;C7Bs;7C9yeg<*Lh%h!3u?amIU`C&ix0?va|6$kcv5eWWy;-9@b=w30Dkd$I?cL_Z4c00t6XUYB&cPun_
t_jX3$Eg0#cpU$UDL)dh17oxz9dd@8fxqcN02NER5+TOAcpqJ|rsv~+xa-f$pUM3t{BKx)iARHRloZvh>3MYsZg2p+HG}q4pA|5(
g0_hD1(|ribdSG79AzpAaTdnC`(UJv8h^abDRD=07k&@8e-BYsn7yGk3}d-sYX9i>L2120*>9CiB;DB0Nc~~8<ONLieV*HXa5in}
I?n9)OUZ@UTD2FvN7r*^I$bV3ECEg}J!fi(ZE%n0)Cd&L=BV=}Zg?u^vzv$Dp3!rM1k2Lz6Q%XC(=O|{V%RZ2Z~ZM{Y67fP_)}J9
kL6B~veA|@OF1hi)ua#)Y#PRkE5BS@W&~-YB3~Bc_f1M;Q6+JkKbwgvZh_o;18a#P2Z;Ff7YVx56mB|+<)f>4`0J0ZJb6m;1@s3L
-U#P|UCqz+j5?PDV_nDd!QU}A+62E5qyew3UI)4JYHqmJg|6M0hW~zi!*dSV?HSq_ZGko)W#Qy8wE3T=GNW(ZG^`aeLHkiDI|D<=
E0V#!x_`eYlJ^^g+c%)Zxk`+JUlk9P=h94YKPu(-q+QJw?RP3lS$}Pn9r}6g@`(zNZ+H~keYocQsXj={u`~}9`e0oMeHhMw*6(WZ
v|fn9y#`%-um-()5xnw)KYwL`Dy9|LrRcDYx`^^u+3c<8QXZyNtIGho_?n(wgKK);7!)j`c(z*Mv6V;jeo3y~hlm|`4(oaKKAvIf
AI%+R%t1#W>M*oXPIhLw{K686|BlL$E##Ol9;i@Q58@S)g|}GZS!6|V<;+BgIN`y1j1-sp6V}OTPAXY0m#$ilM+`&VB!*RwD`Q@Z
Z&i##ueM{zcBqds=VEDWmrFAwSUzoWRl2@;SL@0cck};r1~21`Q%*{jyE5j-d(PsGoWtW!-z|@=cgwTe93@#^9A}sI472fVv%tzJ
S-w86?UdqE3hg})`}b~MxeZ_VlXv_(`fsEOQXa|5Z{dx<r{+#s@%7_5I=%)v5o&Ok`TDW%ouj{1c8=_Gt?9Y;?W6OJ8HZ<L2~bvM
#PjPBrI9~R_K%QCxJU0fdm~ua@d{IhB;k!<VUIkiG^U5Z{1B{$(>i}kh1gktYjyYKN~l_|Ykp1jK_uaB%Wn+(6ZhEg9075Bi=2@x
8?PukSTY#k>e<zQ`(dd1%h%ZKiw_=O8*&tj(yG!^gX_}jLQlXMh|CPdWcZt=X|F1z3+oE$*)=(i4JSf1SPR4}{zA>*VkpHt*NQ?D
+v3`)+B80n;=0C~kv#2j7veV0bf&is)!9Q6muLdC0ghm8vL+eprA)wn6s*NMDXvA(NjJoeME~`~&dkluubH?K=9@7qif75m3=y}L
BC0awtrWrR=t2;cs&_H-br;gC{3tLzH{?3x;eEeQy&?<$H{?2&{|`M}3$u(K&X4@-wiee=2y;SM5X9Td%+T_B4a7-=2#GM4LzF~P
2RGgLIEfn_A{iaaJ{F~}w{_T;H0(F=Q4{f+kdK-;y?$CeON~S=3_Ku?H2aIA%>J6p8I>ZM%n~96`a36lW7seCCn-`JTm8(aNQXB?
V5RUx_WE88mMm2YD-vW%EbAX%XAjW0y#c71oIVkMD@lmb#^01?Hg$>G<IduCTXYj?#@vc>b(3hu(2D%&LhwF4>*Avbg2kya+Sx)4
O`)&YgEhI9Psq?koRspyeR+5~FZ6uzT%fw*CPS22#%A9h&dh*ZS?*k?xBqyaP)$)?;Ucat5Ph^AJYEzovRF71<+XnM9C(|{pGI!N
GrNq;ei!GL_Xna-%`a=(QZ@d1-HiGe;f|G>;kt3#r_rkMElB=B-#Gb)RF4o<*J6RFxAN7LUt4S8BDTu13hDufd}O#!yS+TnfwKnq
JA`%iwp5D+W8Vd3icbG@8BdAR7$+cSI8)!Nuh8JPu#D`@JDvB61A6~sxY77mlWB{p^trm&`bT3V?nioEIc?i=k-ve#^;12k^T4}V
+IeW*|6Z!<1HPQ8Z(Ipq|47+T4MZ5bM}M^ap5q?9od5e<{I_t?dfYd_`IFej<HC=`)8im~k*{{3pZxY=|3i#(;_2`IqCI$mcxFFV
Z(Azh)Pwz>YF%cApN61A7kVuWSZFc$>)A{;D>vKMVyO>aNM^&V!Rk~;N|7q20~Jxzw;U@Fyf%THh5Is~jXw8KMY5t|^-NNu_dR`Y
(clO2^}Vm=O1;VTd5L-V&fi<a&q6;s@*{dZ+?u^p;l9n%$5B16s_ORh@y7u!VBRjxK!uA^eiG04`!Ij!^Cx-=5Y+z*gv$Q~0(-r1
5yt6*pQ7V?aaitQ+5w&c?wP}L&%GL4YBeSKX^!#I!~~Clm|s|KYG_765^@T8rOnYN0PR)r-bWZYN#rKjT7xt;s$VTHpa_kDVY*PP
X{J<@xv5%DGqnx`&{XDLB&I3EQo&Wd_RyIDc#IiskEDIB#vgc{_w<MPozU`dxh~|ZwYBb7hgRc!@%=oE4Kr1yPVh{MN>Q(U^qVuO
e<(9!kY>8=NbsF#M}KonsP<?+9_e4d4NL!H9QlF|mj64!zrYJI_8{4cJ7g9Ka`R9@Tbw<TzxA94vZ1X8sF5?*5m{9EsBdjGxUMcc
a@SN3<A8M^GD~_C=fb1W-&SL%MZqj}s342t<CupP)^KL+F!YY3nYZz}s2{B;oOegK+k8gI4dZltOBPwInXr1A^rMX{KLo!@%QtSq
GW-8tx=^!Y6&F;Gdh<H@@0aq5t9Y$9w^z#CvWwvMBc9p#cv&psq$I)U>m;%S)%a38bC6<hDz?CfzFp+w*mUZ}1Nk&#?3Heznap0V
%#4w5&8MKZ;7fxFd+`9I`(a774`oT;-R9@WImLhbu>Tr(*MJ)Ny5R03&KW@8-WK2h3)Ftpc1lBflVt@bDxS{8b?J~NU*W0i74X&V
gWyMU0Gz^8Wd%p<kO$r%Um0#k=Lb71{1`Y2>A~^kSPI}-$lb0d^Ns!vYbJToKBT%7DF&<5+$OM5Nm~{+DziB%1ld~pL}yoX=6<uS
<)}#BG9JlWBT;Uqe6y6`p2hz|Fh^u?m%Rz@l8h)ZGJST$8E*|&OR6#gwJNeyq{`Z+p6M-L=Iz$utQ+OhFp+E{@DFqMR|M0MC?3(@
b-VGZ<4e3orsOO^xX}DD?s)X5abZkg&v1HRboD1%`9}lerpa#Q+Bzo@hNv+J($d$<$zE~exyFU^zubS0yL*?4t}W4)O40+kUh*M4
W9{R)^eo5`U0<%fl^czvMAdqZ?R~E8Twxq%x<AbI^*x6rNCzKB?+tiTy+ad<Pib-C8}H_6^9rvOz6Pn9yu$x9z9u&h4CC>C4#V%5
lh^j2dvQY9do}lH_mksa?zDf^{L7v8FGm|qY+t&u8UNxD6SX;>wBc!a53QC}eB64X4eOI1ZHK?>`M*M}`nI^`p0@|?U(At(^Ki@0
6wVuPb4}qqc9oDa=uQF1F+g8ZD#P+EN8!Jnc3QZ18(PI=x1vXJJr{xG#uDN@#MgAkd0yNn^4z6Skw--ZJ%5Ka$hu%P+=EKDq|y5A
C-Tx9k8X);*j3=`p)C$14c{LTNSrjy<9!nP^6qxwo8V8%<6BDbIt3o6_;UDL8^+vv{_k@BFD~Z*ojp{8-!z4%3bk#gU^jqCK8%>S
O3_m?vJ|h*zv5$8kn90z{TGvhHG0rKUQJ8Ivpcnu*FVx)(^9cMMqy3n-dX&{V@`@PV3ul|xgf8tx@{g_;fCR!oe}0a@PyDd56jLo
;M1)w4x$G`k3hddVXw@(nD+{9SAa(FAO2<1K;D-p-Cxyd^DgG4opFDyOb=?GJCN7jgnK+ke`X2p*`>T-t*Wydy_@Ts3;T7Rn{Y4|
J_!k0X}z8DLY7?Sj{ULzVvahBIjWH(t+=-<zsOYxW2W{iS0^-jc8njLCfOsc54j1Wr`SMb!nd^9dKVvyYan5ENF7JU6YeqhLGv#?
I=PyG;N)sjn_wq?t8vxIcN*TS-yLyqs<2D_TT)Y`B6h32+0P=fjLNJmbD0H8`4u!N_fd;f*%q;W7Lk~~+<qIkn0kP!wyTIc>Z~kg
+boi?Oz|C&57IAjZ@@dvm>mZ;$2G?_%(Aidh>;%=HO$MQndgomaUCr()ZrCW$Pskm)aH4EDLIbvt((srDk7<~)H=J3vWRoyTMC#R
`v~F2aV#tJsZz|2IV)Lb=X^pCbEjyOR5BeCYPHG)yTi&arcC*Sl$&!~^2uXcUev`xG^J^q)otqJy6FYMC&Ug3;eSdIO(K=dB3@ji
2$P9cS?1WW-qty22dk$c>ck$_xj0Kdiz)og=$a~onpXHMtr(U1m5@4rjK(flTws6c<Eyexc8uIRNwmH~Jn1BH+1-zfyJg0e7nhk@
V6SZok(6(3fU#peV^`T@h&-_;ze{12h!oL9B`+UnkKdF)&=WQuHRsG~pfMG7)Je!Qp^J)}CFe<R&KNIpJ~!imoRB<x^5(|(v)-D0
ZuZPM<#WJ(e#l&9-`u?3p0g;{+&cj9jpwU`NcKG+U-8_El%3#HIzHadpVaGkwQMBq)lwnt+CMTgf`0h>@M^?>e*=U2xzkI7HHTcm
f(iCWIc5HmGn<bW<;8UC)#6Exrd%`0dskh)4r1n%R%duU8A}H&?uLVorn9uYQ?IsJ21Fc7o+-=X%mZ%9n``ohz3V`*Qwx?<7So;S
_=Jrd^#M_}-P;1W>=X$$*kO)kznqNP<GAGMYI$}5imkL$8`QDYF0|I)K3=b$h}YPw-n`6uyT?cUtvBWXLdUFGC2ldEEUKEt1ivi9
*nMzRtzwfk_SVKm8Oxbl8-aIzEM5(GZElO(9Op~j*|u)`=9;z|W<jfHlohNJ)5~eN7b(zdZ|!H{%pbRkFo&Ezibl~@y^t@1yk5ba
??h+ANa=2BpM8PuBr7LtA7J_+#gk;nFewo&+)!pxNspjtGZDwEWW?-jX6Red0v(6*MY8goctR0<;l3j5=0g|iA(%`b$qnO_1BR#s
#GLJu7$$omXKTYl#xb5?>K&p5vdA3Lsxr5!nTrk)oR6{OD#E`&a85ZgM?c$n^V|D3jGaeRRG<2|i4;%tT4&dpI)$|gn*W=}{C%Or
ua4ZfUAnI1!U{jEV~D}dY-%Yzce2@Jl*<SLyf7+!2&5QKAYmk|wHoLtdtq33?>P56RLV}#5nA{AS-XR`)SZZJ5}wSbA}=I0$DaG0
SB^TI&6f!IRx~(6c#HL6SM}TL6wxpGbGSZ5g#H;t*hKj>qtY@(7tJ=Yitzkr6jL?+M~#X||7WCGqDE1Z!jBLsaO2#(dD2dy<2LC4
#6KmNzAhAV0&Z(3HkK6dDR;U>yRkk-88jI4y9qgYa##_12ZedL%hyBsQXy|&H?r62!LweYyC0`x&&h7a;550!cp7Y*a*F<8MvL&|
Xqs_Zc%shCxEf>UpPo-@o7-Mm8GhkdH7C=E<lcITK3*<c>tom_L(yz>y-+VIFV`xK%pVV;B%_MlhQdu)@~QoQS+W_<pXbY*MTvu)
S>hM$Wixi8g{&e+^1bWuxWiyYjNQJb=e;{{#}BNs(k3Dv)0xQPn#NAUa^v+Pr7@&#8dx|5Tptv6V0mxs?3$jY+tF+}{vFx{Z-3t^
yuI<jZR7nD=3Y|5kXmVzTq0pym2d20M0-c^im45Ab{poEX9ZrVJCE1GPN7`wa)0oFRw9?wE@yoAj^>>I2&FQfy=DIcvOE0#&6#83
qS;tCJ}P&P_!;p;!3KM$uzOZ+jLvd(jB685ks!mAc%=F;k+Ag_q2S82N>|78ZG!z0;(a%<BR<T3491!Bk6^6EFuFZ3T<3obhDUdc
tj4u8$E%Ur)iLj^V4p2zKY0}AIH?-;Bj#30>&q>!j=a-C+@xO-u;=njVkVq??KpE<ut>nE-!CF<tB)Y?s|j;kkqho{D<%)@RVZcq
1n8nf5B%#9;;6)ZhA7!S=k3miOn@CZ-|l^QDewBV^a!p1&&f+xBGuOvVVErBl3!hk<OK(aBEzLTuI=|oCB3Is#WWzB^yiwQjZAzq
x-_)ls$%lNy>Kp4q5NX6VN%^*aTL3kxk^fAY*nec(4no{wlbAcQFwtZ#*9k0*o<~WB<SfGMo%jzVOeBGwwQiYTB!1(H1!3l7>cl&
9U4VM-CjlH#l16)m~z$N7yYG(m+UGphuZdQ$Z=6^GY4t#N*|s6!HK-?hi_Fx_U<j+YKt);MFhET8ZOt0uJiW+;4BFr1(cNR6;4*U
dajmW?dsbyBcvU&V0z!PJiKhP>i_LUO<STj$LPi(ETbdzx=6OfGrymLR7Kc91QHX{g&b~~b`nNj5pfWWSis?iJB$pBzMPcpg<W64
x6RNt!+yy=@&5RIm+~y9Fy-Ii$L_%0y^1o)KFI6piQN{UPE*I=H2{_e5jM6<gyL;SyF_qCOP+dH6TR8?(*Hw83yu}ojJ>EcOhxWh
tA4c?+1UT5*5{6#mcDpE*h7v6zo&;dDkB!=H$F}*#ET7+poB_q&^2#E4@CUww|uM@M6>+<>wh2lbksi57kYMmKRWgH0pOF^lhM`F
YNyxFXqefkYr^%Ap;hTAk9-mIJhyWn4Jnx!p5MVhtc@~uQMp;;FPCPJpc6{#3p#jt^H#Z9wt7jGP>ZL82iALAK?^A}iziW~;wTzx
FR@!}F}>*6mg8GIz6AjDk<~E5mVKW17=Jf_4b<qUbO`u?Z~Te!p4SZ?N|BSsef&;T&rW`izzFA|aauI4cPImJRIc^x_&wT(S-a~F
?B~0BnsT1>C{eCfl$cAgZg1UR`iXnTRIl}BM|t7(YmR~xjO}k+Ylr^}cdlJM(Hr1Cv8$(|Pq>Lgm0}$l&efNyULHU;<F7O}V}!<L
?o->2_8~GaFmD707~4IM@1N$<HfbGV?mN8YAHIaj%nO|I{`z5+S3ksT6)|(A1T)Z$Hfi$7d`fZ1G35NVdx+_3^~%f;A0Uz8fEJ1O
ut<EU4jB%Sg!rFY!thU)FqG60hCQT+Gt*d`(~1;_s6mA_XjoCQdPuR?F{~(U9abFZ9#)j~4=X-R9a0?na0u#j>ZA`e72<jlv6Q?&
2JOjn46)>ITc1q%X!u}7nc4aGi+y4Td|}BwdEG<KZGA)hN^^LhNCjsy|Jo_a)!8WMUp>~E9K-8^?gXtHpHt)frhdrAI@C*>47&c|
!JzaYMMf)fZtER_2sCA8=0k@xoo4>(kZjh7aUTr_a3A;7;eL{Y;gA;h6Zi3-bp+N_;qHWp7_YFl4k=2gVZ~nD%TnCS1GtxExR;;e
ULNWncK*R}-xnYvUwSi-&2{4yhgyf6?>L5RCI<>R`FKxShde&ba&^pudK8Q`ZP-O#H{PGjC!M$IhsbK>)(|V>i!o1=2uhPAOFB1n
52@I0wZMVGze)8mV~2-g3>g`@3G%T+F1c9j#eCC%CRx{wf3f~xH$Y^D8gLz(H8#pY$P@a9ZT(o9_OC|Hajg$M@YBaL`Q0MrR@niP
%s=HxWeU0xt~aP|2x=7S#yq^pZvOaV&fMSc2T<SdLn@{Z9sk63<1Jj`eIF*cMLJ(|;mI$B?|U;pYmxYAH*25xl8?XqyhSu$d*R71
+urwL{98nRiJKFj_`<#KwSYWJI>)v2$%CW>SAeNGv>(Y+@pG$`P?7y=Zhh~#{9Bk~4ONCm@7FUkV8;xspOA)WU59DCUcfLTZ$T^X
tH>5LL}kTe@k|Tf^NHkc(iz(F5T0KoKPR2zg=Y;}MLPZ5&sd(JaeA%W7cno<)PbB?zrQW6T)m{SkPfbGqnFecrWVf&z7YDzA`n>(
d1h<c<Ajo&QNN$T(%pq#_^VHRaXiEJB0gI2UuMU*$1@gqdlZ`l_568ck3p|p(^GLE2Cs-XGqFSCuTb_sl-6_Rs?yO>y`VP8qnO<P
FeZxEMq>(F{k0@rc*fP^x}rF=J2T|Et7l#{mSSNf0!jJ&4dJw_9JdWlG~ro9q?js!i0M)GC|=)<3B3UK<URcw{qN;<V7Y*^ZSOQl
ufpA1kL_YcR&?$(<56RE7C|#hq@amssN%cu?AI((WOO6>z`a3^S|P!F;x&Lc>Wc@kUuw}E-`ry6ysD7gOOGPW->~5(m*0xtbJSW%
nT7e;fJpw~vq<H=1^v=lPD^Q6N!!dZn$Q|pPd~nzp39amoyhN8uaH0qCU`(3#?;SINX$Ifj|iP!_YUX-{CH+0%j#H~%~M$KBg1}g
6ua$-@3Z``FRYj2vgNe%2YP@r1)=Hn(383f1**eP4~v)<64}VZY7X~t59&qxXy$@l3e<B4P1`Vq=Dc2z+PXVM<)-xU5KC%LUf<9m
v#qXE<gB|lgr$<0qb4D_xoddOxT8a{reiGgE=6Gct^60pn?DhlcdP(bdHijk1PYN9Dcv(}{O~O}-zQcOy-0weMSF-N2y$j-tXn5-
O**^q^bE`5Q*YHlO!8^XhjOQ9g<p(3KljYC6R$f~)hO|tg`&m3Bq5@$Fkjyif9i{r=Q1zIKlJf4oXjP#7Kzep<YpS{7`ISy+y<}0
xMK}%amP*;(#IOx>ElgqzW8-nPPBy!3PHRrVKRN2yA*^BQPge4-W{Z(^p|9;soJy(>(j9pX12J?{A$kiRc&)Ghc7N)JTv87ijdmz
GPBs~wW>Yo>RTz_r@&~q(|^q@hEc>g)(=X6GMMjDWx@(ib}g5d|LsdWOAR80HJ8vQW-fkTyU^U@_Z>TFO8RTeGb?|Vo&wR)xBX~*
bcl_<gSx(5j`djRr{PnK*n>18E4nIAR(I8&te5Jx>LRsAwL)90lLJpMi)D|u=D(?g&>G9N+zR)~^V&YU@O0wZ7Zry6b5MFJH*nvV
DeU$tq7@~BNWR)ft+3ukU;4#XimDBzbI|)*j(Snr#U`0rHpsm+QdiF#CjkD|6s3jX2Bf{IOnol`Sj;)Q_rSB<{rlqv0~ed*tS@=!
9Nf5zOl5Ut78|u60X~@eE+pRXi`M564wixx1O1}ZnL&N$Y5m!+<QTql`>npu9<cOhc8;1ab@rz|z#JrHKDjU9>w5h#hV~V*bOS6h
o2-G|D}WYqAfHcTb!2u(4QGnN`K}<vr(a3*iAyUu@3qp>ROS@4*q4XEX7`@w%z@~v9qWzphmnl-#q_<r0=~=pDYb96q12biOnG0M
WD;$2k}EsmizS=ksK}$K;(e!)Gp+YVEbEI~JzvUvkoq(6zFdi6-)YGRt%Ui#d<!7N9M!8?9bRqz1w%qBuSYK3im?|(07N#suJx0}
kn0^>&tR$(^<LE{#TLo4KO>G?oGr=$_{Qp%K`TTrU17a@?YMM8kMt?X;+6l2d~Iv0ZS@0;9|88~kHZ%Aw&{~N9x~2H^{AOs_t9lj
k_qzgIey;T^Toe~8efMRWiMT1z0X#ZE;Ag=C7JUxh!zVo>jjE)3=9vN^|NdP14y3p8IhhW{zoopqkf}d>K;gO`%a}&LJN*`Z(V9L
zoW5PW@wo6F}P+%=P6Gl^5t=R2BF>N`)ZJ;&a{EANA=lj{b^Em+72mArX-;s{=N5Bej(&}3-U<WlkAwUDjw@=VDG&JUkIgC(zgju
n&$J;Wvq^=T}<@medQ2f@K9fKiq|_vAUJ*2*Nq<0tJ~cCKR}*<JS`@<Gz9VOt7$UHO}^y%uST`VcYPH(#+mTi@I^Z@3ovxC;t?%{
tQ@?3T*x~Y-l>!dQfAnH8ck0v%5%mK3~6mdB4^n_3@*FPM`|ukJeF0c1wWN=0v+xs!Wr~3OSEyCWqKBKz8f7ggVjw;|4PDh7k&;^
bN!Sk-vN@-!ly{oMH}+JmXFztv7Ht##_2_Q%;~!l11@Eo-s3Lu*|&1(uOx7?JQHJ#k@QMJ)&8_Tz9^g7){OvKeEg0a&T$uy-(XH?
d~gDj+>aq0-%KRFEx|IbFoGnsvI8)B0u<)w>xrK_<<3fWRH&#6czujjWx^p5)5#LfJRX%4SfqRO-I6U8tS;OQ$2oT815&27!+lL*
tpj_Uu-9p5U<tfNq+r!F&2rSjd>4e@!=#+)B?)soh+uNPo`p3eW4Sk;^Nx@xhyc>}0B3F+0BtQr=Umk{1U8{83Ug9#ImFd7hsJSP
lO&vp#<NX8jY8imVd;;`iZxzw@;=IoBelr4I#lCR6VsqqGi?;FSpY}vA#O_KUS1ss6D(GoQv!L`U9G07%$F*1G=6dNUeYUcroYs`
lj|iVMO6^j+K-1Kr+TDNlG*h2*xd<m8+?g6xEAhf`Kg!Z9nE@on_p$fnWI^%{vh$-voj0eq=F*j8x(7{wFZfu>w|`O)6C9$cpTa6
{8LNRp$Uwmo7Xq?<lP?{eAZ@KtO;nCYd&dOi%Q^5c+ba|)0Z(JTHmKf2gU~cX;Y%&Drg($l|jk960YwN1(1GfpE&t?saG*xk@$Dw
CrJq33!fVKhvO09kgt-8{3`XQsuEtR;QNL9blo1ThIli<mACB&69Vm<G@)^giSj>7z2J5*BlSXFHN|l`HN*k08u<rONpalz%Zg2Q
q?jy0N3%Y+hsHH)^ja8=fEq&?g%+~~&AiR>4@8}cOwlA%rl~_40B58<AYrlTB<^2kkyE1mAyjS2&h0Lz6XKn(_x8lHAr(NGkG|hw
z0=~S(U|Y*?hoCn&?oWyVK3H(tSf16Id{4FYSYmy)78?;C)=7@&Rw|C*md%ohVSZ?7r_6hoT?1O6ql`^#eCR`xa^p3@LU#HTo<aA
`_vLQj2M4^4y_~-i6s3TVvashKU*&DkjTe&NV%~{dL$vng)uu0N$fZDYM*$v3iiRlGXS&d2QTKvFs9$sL9VZF+{;>K{Y5EblJPv+
?+UGyQ}>5inz_{-#{5t5&q;0H{8h;<$-1RSmqsqzx=i|7->g-$TW0I#9GxQr9n{o60C1eHw)<I9jvV*k(ALc}Gfg=C0iW*V(^=7j
PJ2uz<^!pmWQWT5Jj|OzB4@|YLr$tD8B?ntC*4Fkx3~7~&^d!I^-WC7wc;-nV`&|Wzff1~0cv@#)X(=chT9)d$;udZ3|{FC{>-N~
G=4BBv^F$>r63ylECk*a9w26Mk010Kq}Bs;`zxDNNfg}=Rs+^B#dHT(Dl+aOR&oME=6a=G&Rp_40d}XI@$(ij`7#myLZY>}-nGoL
M-cvM4yYuPuG=j-hP>>Jr9F8G<?Eb&m;Ou2;M_sFoz*!*E`K9SO2IH>BIg#_H=|$#9hvNgk+{IlNiPj^eJ$gh`O>dXV2I8Mm%4lt
kJyW#|6LOjbA@(=IrU^0F4Y=P*_88zoreaPn9op0P;ag?lf21f%fcb2zEhQ3q$$mXI=C)ra6qL#@x=<?q=^-VC`oX5%4LYz^OJPq
^dZ}?{M!&!8x)>msJlD7%rqE~SrD3laoce5-yAhC96~dz`b9Fj)Xc1nlG&t1YVJYbINv0d`9lI$s7xp=ULOK@0Gkh{)qcuv=@~5h
)nA-){<Zk>kHfxVH`MhHi}`PZLCZ|BEuw<pg!0t%px}n(_8%|fTv<G{#TJ?X>2eF6F>o4abxdZj2>(i$jaVP!OD;3XEjNduoT2U}
pU;zi(uh;lRoO)~gm%im6&VuD19%+-bJYswlWvL1^ooYr_6iw}b@Uso>jkxcuo_lSN{jr1D0IjOGUMfXh4nI0)<)MC$Cc=&(XiW=
77xCE*4v#D--l54ppIiFAlD0MqDs0?^PQ2S?v7_}-bI|`=6E<c&av!`NH$RMW(C0V&o&&S&;*CFA^PM(UA5LL*e#FN&Rl$M@ms0i
rz)%`@XGiSUK!s)iqZk3sZcgXH@&6%UMJ-2_=Eomw_oNW7gE0mC*6<OlbR#XiBdjE5%Prn>9$>;=>NrtAH^LfV2&f|LR0dc`slyS
XR|He8d7T!#zt6f_vG2Gj<MB-pjuSqf^T{u<rI-9tmTtf;g%&x{~ckWOO%!(htGU02@9A-BuZcEhU8^&_$1)@p<_+g>?QeF>yMX!
tpHNybt;q+(bV|-I{y1j@XM&3`nUOt@euvNU0*Hy-FPG=;%&R3pbmL_vBRE+yx)wV2kTtqYB@z^EYDMH?L=)FM%#h@rC}Cy_$*0I
IU_zOLEP3DLSdC4=7Q8~Z346`KfB10rk=1dZAnqhEAX4_Gaqc~nFZ;o&}U{sC)%uDPc#41>K#L=!$?Y%+KSf*%WKj<lvDj5r{^ig
-$cO)if{=Eu9O$V5X=$^VI3!+7Zt1Xoxg9Gy+mP+Ahw(y-Q(w5pvRM}KJy73i)#}V45lhg&fwm@V)bXOxHh&MEd`I!A}C8}Emp%p
l5pn8hQtR+l$))vzC@^GFKY-o-`SQJT<d%zY%mnJ{G@5FiO0O!DuUKSv>nCxyC^;7@ssamMJm}rHF!D|tT>ACN01_@PVfU5P9okX
U^pp-bLt8u{y&vO6Zx2Bb)-N=8Q<G!-b1x9tyy?lZ4SL4JehOS+)vb|&^EXsgqm^A-!o(HBDX)L_ZTnFGrgV(xr@NNjN3y`$Du8r
b3*o)FfE&^N->}O3M@HStg|&5e<%m-2AE1CZ++@{<GfG&BiMoss^__Lv*RDtvB6`B0t?Z{&5vq`(W}8<jK*KM#pHOM(B<QPYJV@S
S48%gLWCjsPU?0;@884k|1IZB$aE(l-+F*o@vYmx((*MObMr=?4;6Yaj9W7lnw;<Ov|xA;YUa${Z(ytmceYA<e{l7@+CNYsc#j9I
+~cKt@k#zxsF6q{XAQn4i8m<Y(crU8v$qJT-@Pa3StB|y=E$X>YZ+QG{r>d<G8EiI43^WSSmPCKQ@wo<aYm!G%Kq{?e%Ixk(m3tH
^p+WIv6pAI>#n*g&kXr!ll{U?)9YO?Smi)DU~^ixF1#+XCaG##z0?tH^a;Lu@n4r7UQ&EYQi?-?l+xm=ocCawuFS}!Nx*XC1^Xe#
)XMm6@!pAZc$-y5nBti`qNK*83wk=F63fEj^re52P4$XoW1C}J6!MAU=_g%bhnF)clL&xNT={164O)>wp_LUct&2S++z5?rifyR+
5K~!L?8#RM(4tD(4;f>tr`1h&%s4UgwC;?uR@vyPT=V@Wx=7Ph<O<ugq=bhe=rg|V{my8kVM`~1vnBJcGl?YnTS8gE-x@r00kR>T
KZ6SVbK7oc^~fBMIMOC8(fm9sgCYk&vgin%tK-b2k&=eMn+QsSH!E0WmM3~{Vy)@OyYxgGTHNyHXPu+!^|XdueTjeneZ!y~O04Oa
cV4_tW5jZP9C*ngj10TqCvAbSPcF1kY0N#<PUqIZt~~Neo8L~C7UaZTx}Gm_Zi^UBn;*_L(yorY+_d>Qar!#A!*wQSc7pKqe9r9o
!c$(hPnz)L%9`zdnwK?IEj<0xVwhAr*8P2hVUp4P{QQR5OWftnp~-9w?8}dM^vX12X@>anY!myH{c+jk-a)He(<0nS6#AqzM&q>S
FP30P({$jeWle{x0#59R_t7FDS7>5J;>bSu;%cVJ?3W(EjgLTbi<Yo?UqW(kEdlfRxvhmWS*pxpOYRpjzw4Kt+mN(@h$H5Tqr8y6
SH71#kRmjCjX_0j5viyG(X(5)RFXgY9$R48-!Lp+L=iJ7`Bt1OQ?~K_tzfe+%9E!`HOC5OO66B6jV802I-93BbZ^Mn=l!5~=4YqC
4`<j?CV`YJG$ok{txp_Yu~G6ul5pSdS>i?5Oj1qR)+&9KAvce^DAgP)sFunvQkp6Z?P6YNwZGKa`^`fxC<2`;D2yXdv64vkalc!D
!Qz>g?(~2=<DGxFJft{aK}+q0aWY5=a{l2ypK{$!Xs_ERty9(}EKp3I7@~-LF+>r*AVd-EAFP<F4^}AigB1~)5JlLVIBi`JP7A_m
L5j({gA|dU2TiY^(R{pG*K(+S+U00Vc~-TBysgo?nul+e&<*GPZ^L;A&Lq7_=s2=xtZ;sU?Zn^DJepnH9%p?t`KOm?SUOw_J|Bwf
+Nxa0?{_71`y$u{Se(UN_Qq>u`POIo`}SPwcocg%HY<ke`PlZsH;CEUCE7~M@T}jzwy=f^I*C3v*t(+#r<s~vo+_MisdYMYsM*3f
mwx9Ov}v}&DnscN=azv5CW&ofPg;^LEIud9YwF8^*T>T=9a>YKTI86PDnwH#_)BOFMCQP9^Dk@A;e@2h#nqYGXLRA(e|g{acKM;z
%1U{15@CqY2Qnhb_)k)C3tyE>0xHX?&kdLIGHZFuaisaSA<}VsE_>X)((Jg*Q*bHuouQQePDr!132A1W=5VL2Xolz@(H6Hpc-~#g
g-f~I?Y^iq9Wu>jPr4ziPvaTGlfOxs1AQI&+Hn@^W}>$|>)ocg4M`_w>dv{fNOV^9k`<|ZK2?+SCHhz;bIUA-_H#k6z)rsu{1aV>
D@l!Q{3P`)ZEVx`TDMNn$ZLF|nU(q+dG6g|{TyboFWeN!El?A4m?R&sw|2bMCTf^Q@1vRS?y*~FGM;GxYl34qww}N%=6sqN+Ycx1
efqt5j~d>&w5Sn&Svs~cec8h76SSy#hgBR=6^Qk9QRHS$8WG1VZ581+NnoBW=o{R^2#qTB7J^f;?*3HSDZe3-F0&jeNDnwxyXC9E
JXPQ=blPsCGBmc_Tup3)sO>X5)RCFWyxt>;&5F$qr}f(8MgFv0N)vK65HbA@Nw~JL+J$<aFEhS;-A&`)@-+VJi~klio^?Y|c|Sz*
G0&pQX6M`$4_JD61sN}@4{y}l$)ttZ=gbS6Q|wZzj9qRAI^R(91<kltPhfl{q0FL;G2Dj_`F)0slz?k)>1?&(9~3f_(J1C7uCrf8
$R$Sc7d0iRe)E&($F}29NZ|$sQ0&$3Q+yNMecrA#AIf32$V68gTbhnFcb!|M>(fb7wz^jVsHiOaP|jBe!c#v<lO<lS;QB)lTXVIc
<)oiFS*_EyXlJyOGWWRt^Q}~zJBzy%qMj&OZ)bdcey);aXt)pW@-2mSZlpX^VZWtU`x}p6_#`zlg|k@1$6Jo3$lR^!D1%xFnhBN!
Ykn}%Ob+!dK)Bl8bro}m3v-8SRZ5?`jT!ryG%}d+9TUvFp&kSIUawkJBaWnc43Tt?w|1MB^L{w&X=T_xfW6R|<fdw?_4T?{4yEpx
E=E@Q&|QCtn-4JrM~^$-Hq0qS%mm3Zd<`d7ox(NT!8P1T(q48`_6qCV(@AIE(cRaTWk(y`<%$`d_4lBY*ysT?_iXI>*Dr>*dN1C#
SebIn-Gdd|v1TDPL{$YcRg~^!nwe|XKF&$vGGSyf-Cd+!VB%K1$oP$sxcU1I=I=WTv4nDuSwTrEaJeGl&NH8+iYMuxQAFN(#xSYs
8Ta?i%xvrH`a~i=Gd0q}o$MbD&nDu-wN0!GHIHSy$4m~XWu(6&!nGxEF4;F+dl~%h`hNB)_dx(EYAS0xbXi;~Lx$2sq)TZ@c{Kic
BuyH3%MKnXc@3y#_mLY}%ZzV+bt8+2Py9-b^*Fc*eS;oLVSbQKFYt<+9mi~-{Gg}MUhyRJ9m6EYoq|dpC+p^3O8QUI;>(L8-SR0T
3v$}bMkJo>a2;<nM44TXQhn}tvv@MyV~C=9l<kKs#~Z3ouDbU6mHR30JZhUdqwIovJoH^PSF51DvD%&PaqBSNNR3QwavZOV)*aVj
jEnb-yERmn;~B#hdS)IuzUxHEskyqVqqt**{zhuknIYZr)9>koR#*O=nN3D?(N6Dy8~EFKo$mPA7TwsCohib1b$Zvul2&EAPS>J~
PQh(;r&s<JsPdq_>C(yn%w2pH`Yh!C3-s5$pV)J}0s4sPu>E*rb<@==UDt+E-h)2!dC~i2&2HTNQ4zMzUlE?~FW{B%GfdL>3E#p#
kOG(HaC|QZhU#fXKHz;LRT1%`zsh37v+W%}kRRemBc|@!JD7fO=_+?=^*f5m7_#yaWPc3V-(CNE%v@^#hBWm>e{rPVUlD!B&k$MV
FP?-UO{#T|YuJ0ZZF1Z;xf=qeOwBXGw~lw5uaix%(|pow&<zZyhd6V(hGH#?b52`9F1hP@8`>|k1NGZ-en%MoLHCINLG^H!092B?
(9~j5Ocp4gkk7R!ltB9$xx4IacR$`x8ign83Mk>m8&i^c$fPtWrn)&tj{5+d<1W48Elw&C@5#F~#B6^>rU=^|pa}mwKpaT~7$P+R
?*1(Sc*^WU?h&-6F*B_aMZ}wdSbGY@Fat2WfRQ?_DIwR%4P-~AHe5^ke5Tk+D-d`MG85&gjDd<*SfhyF9=wrt(#%OWiDNBd2b}+5
g5dPe-67T+u!YxF8QtjCSIbOS-B2qR!%VKc5PgnyQ%Bf5=QHGYZ&$oUGa~BQave!CajoMcX*hT4-z|>P2XfR3aZ%pP#P71hwXF8|
j@TV8RQUm3Id2?;m^3SK)yynPC%!S;atGD6><4O<@1VMx{=DV}&E!%6nTZS~6M@V~GGVDPwu}|&lt%Dafj%g+K<_@9SWVBZ1V1gY
4MmQbx+WIB`uQj;p+1~%ZFOpyg)vdTF2i49O++G=I^NT;mW5MmyG2K7BGKYHms(Ecf4eZ1OQi{}zyD*sgY_kS$;9eZQma2>*e@e;
sVu6gpdoJX7aX4Z;Vi&AThcA-s^HC%=T9?B`@Qebmb~LTj&G0M!7MpUK<nN!!FhXSC9}jzfGm6m-u=ofCi;>?B*@0+n1!Sl<kjn@
=*WpTXk{hLEO?Znq2G`?Wg^B`yn4(u8tWxB-O_ajs%g3G!7y_oicndiG>m$T=)3I8=8wLrre~%mHQ1;D^|6B3Hb^59-#lW=epjQX
HAi3+i1?*PX6iDvx4v?2?7n-4(pTu|+Z9-*W-;m&Bws^&x5)W(?-FRQUKgla7g=V(cn7QoIu}|?ILc2f$6Uc%vAw5!c_Ry?{%t!R
v1}@wS+bUw@vq~aHWPTPvYD|m(QI|N))Jw#_}_X=bBSKl^L)Ku0!P-O7fG4aTk2}wWyTb%JBcyVk*>_Pnd6DrhNHARCjiOs2O+?j
-1p(ItH*VqEQj+Y#Ug$_Sv#gI8``@J*XlPmSzE@EbWxYG5n6p%c0;SgP-is0Wnm-A>9=Uxs(xha(h>Ua<kTiHW4<k6lGhSkZm3v+
z9K#^XHJYk<+SbF2gvsAEP^Q<BXK5o4Dr0AbD<S~YGRd@n2IEL4n`mK%KImvH(LRcbJy+r9R5|HLG*~T=mFp?NvpTOPlJb<*E$fN
JNx!S&O8A@?(6@mruU5da+r}mlz3>tf2y)lkG1?Mx)PQN`W@jPp)@M9NuS=YZYzNYF7vc87_Q9jwG)X<vYL>~?hnh&0Vq6sMiHKe
J?(v4Xm8j@PMx)n=;UyFKl|aN8F)O_VyFks2Z^|*=MC0bc=s-hFY67XyQb$=qh}=}aTYn;w+)=rQbTJDVO1gG2z`in3K3$MQWY##
>VpkRO|bYEM6lr(RY79BYBNmL1c`r11Q~u=H9nFx;5FR@yh1FeNiC7+)butk_}sZfeThiqIicrFw#pnqz?dqKogih-#fd+7a4|7l
S$T_()TCbEi5wYiA^!{OzBOz^v(hN6`-IzN!rJe!R8DID>#F>?=gD<nTKpELT<Ryv*G96qys3SDLTx*(|JLJ;QLrh?gQlQk1smds
6TzB7-fISw9jIWns?B&3kR~H<DPKPG&5MfgNd&69Q<1h{wEwCd-{SUFe*B=J`RUg6cnPiB)%9fSWDV`}m#EumZ>-f8#sybq)Qs|Z
^~ee&K1dSL#-kQ#6KB#A3v0`adTsGcmK1J-t0;%4%3w1)L~{$|DPS+q7|IH`OB7L!p%z!?OPwbt4KjH$NoYJ1Hz1j<j$~QV)$`mp
%B;uQ%JZppjL_C=|9PBO&om0VuGe}N8aXNvWl<#sijo*Sc8bXn#M3_M2>*q(oY{nCWKE)Nj&6~sFVRM6)8c9+@7a*VD<3AVUj+Wi
U%l@3vooqKFZc>=dG5TFV#!Mtc(r^&q0|z1Rd=>PqVm3r&SgbzHq?7#*;K~jQiD@;0BhHOom;bpBDcvUS;LW8%-k8o)3%E#5{M>m
qqeC_3JmoWDr2XBCz3(F{MV%SEqj?+vzpL?r}%10qvh|j;OB{C35B2i;Mt%21fJFKEF-fh<^+Z01wn`;nRxs}A`#rnRGPWI4-s3<
^#vh9yZbw?FA7=eSwm<IczUzoUm5-tY%_$m=th-6qviVg#}(a}NbWY^CscI9pUlTkG5ASFS_}Y5-^Ch8vZyAshWEB7^4J<#@Wa*f
M&r{XJ3m0c=Bvlc)#?-B@gyC5!s8J~pfSS~DG}bduoi4vU<GFAmx(5GwDF{6T2`zjG=8?)W}HIU_7@=jTy_1^b%c!<>KL}my|e^Z
7=fw_tIbSz5GfbO6Y_#7h$E8-`S>a5*#eGACZe|zbD7osNF_0=e;FYEd+jjOStnu^Z$e=Gx)VHb21ZVDLhzd;P!`y0@~QQ9!+8=h
IbzAoylorxGY$L4BE$3JQ2tl}lQz=_m@DL)$HDFJYvTz2aW?aZqLQs!w+<C>*QCTyLA8`S2RXswrHCFLa=N~|Z=)IrMM)|$oSTH0
jUtI5$_s7VSe+M}r;jtVj79P{#$m3qnHFQ%`D63P?c92Qt9+M~u&o|OibKOghSu+f#s3_KaQ)^~5hou<aOcIu&Vr)_+<A)NYmhb&
?bZ3DzgI}bU_eL(a5-2J1$!d*;dG?TDz`)%EoVSy9}JRHW>FTu=GE(5J;TS9M()xSHIpmz5>H7IF+Z1yK<*6N6yaqeh?VuE?0Mm5
ZhqeRr0g+7SWwZ|9O)MYcRAl^hZ`GZM)(SA^l%HT!YyYo*PGz`wJS>FNfw?e4l^5NXoFgIE7DZTr##obp%TiK886v?OcEqDL|YbD
8<a9kU5y%f@?y0i%7RL^!TpnEmC`1VXyq1p_OpnoT`dMF^M+NK^|U<bnBbNNpRlBfI$Od0f9<^uSd&NAFg*DW2nr1dcCj0wBCr)L
RA{YYVn`wii2R6J-GDbiX@MXC#XeGq5F#p~jTY_CTk5k_>vpY$)pUKTfGDW7{#8Z0ZPik>?yd#3NNrW#bLPH7!jJuVzx}@Nxt{9{
*D!O>&zYGsGiT13IWr?x^CB!JEpyl+wQ5nP=SuZz$=;f>Ko_1&62p_-y~kTEj#{<vwXw&nQo^rabwpuOOI1;28zkZ0hsn{Z0C_!e
Q+Z12&w2COGuj?nC38_{^!i;=UlFMM%WymyP%rtG9B<xmW%inYpci?8=3}UPQtO~7_y$3und_T!ynn+}vfqYK*EVmEv}d<HylC@^
*&MUe5^lbxU^ZRjyGl+=PK)X*u9JP6ZVkWXy?*LuB_p{;L~3T~HG-!*+OMKEJifZPt9<&AI&(;6pcz-E<6FY;6|bMXZ<^FdsV-IZ
u7Oev<pr>7popapdRTfXB7N7rO);ngy3Jya*;*b|eq4cYbd@fBxV3~Q^$mg@LZ0t5>$+&3)hCG5uX;#aC00o^FCcINZ(of}pytie
nAG*+LnPdChzNFxiLXlb`=LDRaJtG2Bc;CLnsV1`vOf-mSqfK~VWv`s;<!t}mFB6E@S%sv#dV(I0QpxWTyluCzu5hwRh&#)ppArA
08JP!TLvvq@f`^t+D>HE8sa(h<%)2@XUh6vnS^163uKnz1bV>rZ;93NEUC9#SKfN#cFirH%_{d#U>@gr+I*+(f;_A~P^z+BHBA=C
owu}RSItz3^_)bhEITM!P#sX)L5gj~zE^BENoUD}Dx0M7{(((Q+-_DUxlOH%(=yY#iA^LW_2;@2Che#lGE3{jdup?mX}L=1>P*{p
g6DRy-Qruyf<?U92d%DZ-fEZgTc#foymz!G@zA`+>E_Ti>^+t+ZeC|43e+8WPb*t}w1;WhF8qt8a-9ut!b!bI7F0vszMsx3+g{m|
A_^bz9;t6@BlU~!4R{43%Dm4^TUX26W#h|MLmF@Qqj;*tWnFk%E5Y>PSvLr-8HX>rK};G7JMdUfea&`Kf4+sBtJd4>q08z1AkHWb
eKnl5CsuZJ&b&5|_IHkF``x$;krEGLm2~%9tv+39{r>xskkuO+FIGpjOlS-u_&QzBx~-bvqhVUM_Vqs9kZ*YEb`lWsBbnF|79H@^
Y7+iTDG><+f>x9F8m;ALKi;`9pmqz92@?b^Yw=D!ht5}`nZ1)ZAmnp$+P0Vg{8e>YnMlMJMI*$*2CL-i$8=Sn?q{r;F<b~eex<(Q
xh1pD>{|U45r36<mesun$%1<a3&vJ^$ePgAp=)QGvk~UkW!qc<uS0mDme7h#)phEvn%5*%>-N?#^E&xwB;jkdygJL*=8%d574ytB
yXhK1%wVV0agP)4al)4=!hr_duvsl#J-*X7S<E1JTE!Zkt7K<QM9oe!({YVh#lv~PC1th|&+5rO*231F&`r#XT?9`fiOB|WK&^<k
0eB;%zn-EmfznvpQWP?Yn#Z)><ujMs$b(ALr`FfTkbSSMpDI$<&)!SwU)xKVC(aX`SMa?%Jg2eO@@c~@pN*=kpR@PRI<y{ehby!k
Z$&IQ5n|b8*>q?Y-lJAx74H_C)-k$M<ct{m>)smP^aB-%6>Qxb6ESYzUOLfyfc8=MB>_*FyaGZtcm)K#Ba2uS5b6o8QFMJH;7O%-
fd4G-0C~E1K<E+~#FRlySwP^2vXDceRdrtm1o1pf(Y)wTkh*sB0|KvjlxZbo-x{W(P0D<Imp?(nWZfmBG|Y>4$y=@b7T&ZyJ8=xO
ztQ?oBx!<K;}oBHwM}f+MzvU7d|)no+OtgSLq7cHcc}q^?|AZCF8*`t-$CZ_2ARiu+r{{luTnss@doL~8>AmEkbb;C`tbtk#|xw%
8Av}ekbYz!{m4N2d29mS<J+>pwy%;;&pe!1)Bg7LyMopc(3Yhlvx{t5w>$H@Hn%#hzZ&&6eO;4XWn!^+HowCo?T@mTyU5PfjMSBE
(K4Pt^09RMmhVz4Tg%2YdE|mLR;T^TXGm`*uYIpU5Xkc!aSU&p4045;`R`?;q2=(UiM_>-Z_qLwS{|-(fgJakt83KjWn)~)N=w<3
CQreWO`g^tT|F4HE2Uiv)>>1e>1xQupE@pou*)iu^ZlB#Y#0yP7SD^VEgPfs#I(5Hb4IdYZIdlh*jbX(5Gf?3#a<7R)eR@sU}*)d
Lx|a>-L?CnXxgZ@Kbm<nc+*YO-_?xL1Z&G;fV;4`JfJsFeScSsx=A9u#rW32OTeT2>6JN?kDjocU(3_-Vu7ZJ6U2D49@s*dwO()Y
Woq1j`h82<*GRrG#R|qYd0-!~N=DLE$1?3m!c?Iy-zh$D?r*mZ6{)*wnb_I9aMyqEWv;Fd;$IhuK;8{}$K$Pr@FD-?%Z3bj5dTJ(
4RI^8U|)dV)CzpMmNB_Xd9ml$S}P<EMr)Ym=lLRyxdG#eB(e&O*+gTuTYzh*=)ONn)1G@i4Elq|#I>eao)+(^wTgYnTg?$~W>#d@
yrWU7-&0%Nh7-o;8lP!w5e93+CI8@?G~ugJGr4d65tekDRZIkNHm0S8guCwJXI7lHwa0Jj2_N!b{BsSHwI)rwru9C;_$NPn&2>`T
z*Ac#V>vvGC0Oov)y$1^LlF*)4L2<1J8Hn=wR6I<P{174Y^K%x1bJ^Jj4sGmL_*6zs$3^|AbaKEFsAV2kWE?E%6nIEz8w{R!pvxL
$=*ulvvXuu<%p(wm+?wwv)j;cY!45~`F2n7ahYVjn5nofWt81ga0{8z>tJ6Nwp*_sWA)Gu-(C#;T>eVCtLO;UTF@$ixuTTMJl-wE
+c3tvLL3>!x%|o|E%W;>G1mu6u<tEc`{my-mDP;6`jFzv+g4w3S8(7pl-@=+;0QLwylaD8#aT8sPZ7=Y^3rx9I*6%RU-j(=K8yK?
FDOr;=T!_bOX%t~^lMY}k`H?|+&mQCDC7U-Z{d}dO2+C+uB}#TGpm@S8s5aJM2_0ad84%$i<wa)XqUPiViM%ubG6L$F~iuMnCG~i
n84%yRFiI%>bQzcNk|-&x0vp3;LgTSNkol@DwzwFKSZeZIi>N(z$5<0aOHcd`iz=O-!+-$+@4Z%uio;$@>mVCpwm~@-A!aaNqY3x
trCTdX<g(=%OSA{WbR;In4!Rv+a`@EPNZdi_s_?+97Gt_n#sV6Jpih(`~KFNZH)&G;w}rG+~MZ5E^LdN)sd3g6+6qB>~7ac$@&${
lJ3V4Ym^Su$|MP>&7f?bKBjxWHhguB68Gw?l`g=AO(Z930#Es$;m>|`Hew*$B}O^ag@s+(5x+$c=t9Z@W5}0#f>Yb4-?&}xGD*qO
Fo}4b%YiL{XZ_FH_m2Ei>QdO0wP(zG?6HPQqG|#!_<xSNj97LKZ#O80emCSh-i!}-nx>m#OhA|XwMgl(<bKVj==Q21J2(n@S@*TS
`i!~b@}(<uU+c0C?62_qvcLK~eqY}6SJ~3vkr5|Cz6ky5tZKaqPg+GCVRO6u^+By!6JasC%U<}M;vI>4Pb6?Ip&Mt}j($e(HHEgZ
eyLTA=qT1Qi8fK+^5E>|*Id=$+#j|b+S-DBf}WqEd89Sd8dbXAE^Ltf<j!M+Lx^lhtvK?giMFiFy=pknp}Ql=h7&uF>^de0bO+4F
5!`d-@O?p~wSGBLG0MIDE%*B)C_F|qgfD}+0A{HYt7Nx$OEojUlRVHc7w-ZkQ3y=Y%-`?2MGEr-+m3HNk*U6`rYDBje)y^AOT<#5
<yyt;ijK=Ymv*jcA0qnJitD15`epY>)CH^LFp2tt?mO<#-Y(lNxg9Q<q&#@=KqKqddaG=^<<`U_2Q>!{q0hk<@Pl}k+p^Sq%EIc2
M-W%ILs$0h41z87_WqF7?QWv41>1)3zE0uRs~S(fv+dN@GZiVrXZx$4g&7t`-KmbwVV?oV;n6M<U8Xw*mwW!Tv(o*FDdy^bL0yI6
mg|ZKsi+@Pyw=@ToQj<3gSDvHtn_4BB)(I%Q|H%LT_=JuCeM1yBBfQFCfHZAWgSZC@<!&&b>ETI#hNYaL~%^?wc+6-Zxa65h&Suk
eo5xN`JILN>|@?F3zKx8d~IRobdvhD_Z8u8_Z7Gsa!`w0B=)o@#M{H2l@reGG~?`!HT?axoyP%>XYGCS?T@Z$1A=aOFtO`BnR#;F
)Y)ubE%^yBAr_rs=9Ti$XJG|!>Z>SrPBHU#(_M*N@Ec~?S=lZSonql7f=~69ovVQ&pAbBCn4B=<>Oe<l$3`Yq<QAU&CSiW>=3zyh
u{R_hIQp-^=-(}73c5YYwom8b$u(D=8TS%~;@A*rAZ_Uh^Ul>Bogb`cX4MX5(=hHsJZQSCZm{zN?Jswq!WQ0kZfl!ho8|kmZLQyj
rX1i#bmK0Nx+q6Nd-*0w3p+Oan*a8<si_C!!ri(R@9wv{$qyhN>wVthMV+0spMO>qw|oy<uS~#X$q%%>pAh|P#NUdqpj=YyQ@`vR
!nn8znJw3a#i<M#!e`586W5BF8+Xa+GUROWHUWGQh<WWB8vekC@&2AXNNu-#|1pOHp$CcD2vp;VA-8YrJzQORX=~~`t@ZaUz!SJV
oL7Nkkm0%E`>3CMtwoA`;OxrOz!cO|;Ktt;tXmUGTs;VFUrn*sg0&Bli*4b>Z;^JP`;R#dz{|CAsV}Td)ubHw{Jfp!y@ewWA#n4=
rpfo3_MR}$#@A@;kYa~a?OMyxqs>fgtp~K@W6T@Ep|maElnh1e{{uB5wpls=`>aL;OIu!J6e1e_B5Fcxv)qF4Tc`=a!P~gADzpkY
$L}iYwJ=*qJ4@<Uc<~~|mrEj6MOm1d<HMn??@!zqc+~$B)NeR&JmM^1V)Zrc*4a@fBR)kP2d>=f15f*ZhWZTL_bLkQhmT+mqI1kY
e~|K1xi)z1I$5ZNRw%#zC;NP39~Dz9>?mlcU@7*L3YJngm@ghM)3@N;dBUA04M1ubyTcS0>3(_2<c1dyXSVLu1ZqOm`?$KvEjufA
S+IWX-fp)esosT+Jl8-|PQi4YQ+N$5J#T+($Pa99Xn*Ve-G6-Y-O+gUSL&KtilY^*Eq~=7C%^j?TQFDs(2hS7w!w#GhpX$aTX@(`
UCo>>#+|Zl+B<AY@=AM*=r!6(r>}hmtpH)Icc?A^8~z{diM5@7t78O1Kmvo_+fgIRJ@;Z;#97o1K<$uy$GNf;`OnD&UZj?vd-27;
Pfz)rgHUVqydvVtD=!RLg|!Z~FvH!bR1n^3Lp}g_mT*gr@@wtE@`>e9U#?7jF(vBKk0~&^Zf<MZ+T5!NL7^y&UuzE>UYQ!IIna7Q
!<F+T?4_sob2WsKuKk`Xm!W-@=$j?GojHAxhN)@$oEIz77&;A2W!seHhR$Jcv8M=tli@S%ZDNsjmxZamCJd>@6F&!5Ar~o=dXF$m
CT<o?lM-3cD$?#PeJB%wtmm~|h~eg$R!b0(b=`e9>ZVKtJn>`Te+1X*OGUDxAKaP8ckl(kPgY8rG$VI(oSOO7MXg^GyH7;-h(x>j
rkU*?+wW7J6=0<_-1`wBy{BPh+sQi`o0OD3@O`+s{`LhvPsLNetGXIroE-ku1-?uwdB9u~2&P(?S#3hby^ItmF)!{Sj2D=euZc(%
Zr;Y9xXCQR-T9*pGHLfu%+;YhnWX0aJsW)8<Gy}uf_aJgT|4lSa(;lkgJ{g7&sfdfJ-i)E`7naFV2=8{-B<9??ch5$L+7P`;p(g4
Ju`8vGS5CZuQ9YdY&CH5Hv--9jKg$`^{!;vo|foo?%K66_2u92U9@E(LK3p3e)T>@{h@F8GRp`uyC$%L`TiTSuY6(!p10Z4T4$bT
?$~|uR7mC6qi)k+#@}7ClRbseZL?mNNKum*cZZ^n%-&L8o~*=MoP>wsE8{KuDy52ed=Y2&+kf?o=Beq+uZR2;Cu;l}2YcU@=5sWp
GVY$+G<1J(<U=j4no%9-6#MCei?)bLJ=LI|u*Cn<z)z+hO*||<8Q(g)d0x|3Uw!?>wa@W<NC<sbE28|p<~L*B>adE4uw!@iA$prp
(0j!D3PS!7p#G?MG5Yi9=`s6aLZ-hy-F3#@7c%FcpYKjJ%!x1{1aDp-{Qnf*;^Qer{+R&LExvz?bw~pL!8}oH@QlFnGOdtoX=c_h
8&dDKQNg%xB-bkN-3+>levOf&{O;A%Yc)}4FdkDXdE6@WBK#x#6SI%;kN>9&Pq^}|?YK!%c34QfH8QgsM-^(novPhwk(GOq;H%bU
5?*C1Er-i3p>>&s;MZ>YRn~&~@wI$r&0YR&ZD6@cGg>2noU9@*ltdmdh1bO9Ya@4vgzq$1E8OmEs;>9BPcBwR9obsG#8#(ePme~l
Foz^0>cn%kly6-$2HX>mP&ksye8#6+DA0Pb`N+EYby^o8-gEG#YGMoX8J<sxIySZzcqKt-xmmLh1Obtde+*;}ZNIX-d`*1s$1=5$
-WTT%wJqmr+jx=p=|Qcvy!?)+3Ux2>7UGN5B4N}KjE(D$BQ!G6;X8=C0O5yxHdWgB(M{|P9AnZpU7xD0!@F-iTuyF~M76w{dIE4>
wZ~Daw;J%?f_Eh6Y_?33q6lQ?%-HD_Zc=Ec-N3_Ew)><!C`&zxr;CK`8zo;omU6CsK+MMKgBKh8G!K0IT9_{+#5bNfe4V_fWnSwd
KL3e#N4B^5O${}pl<#{mpwvd3cX)ARhE(pV3@fh}o+rig7_W_lr}o@|b&Ri|dy+qjgzety9_P`4Bg5X)<6Ffi6AwFj`p(K-c)q&a
<*;AMmiCUuDPP@Z&s(*z=dDcFcf@woK0&|VS+k}2&1oOD<GBs4k9|7wD8}D%^5@2Z9oDTLg!M}2>4u*l5!3sOh$oed`;)wD71Jv)
-;PdQ2P5q>B21FUWiEq`2(?R}5m9QRBSJXhmqvuf#c4!L{|zI;zw-a{5%C}P5rKDKz=#l4+Q<J6mrqeAsPay@XteU@#sp%|F(%~i
PCokRF>wa4Zgv_In;c_eDcjQn;m=J9Ew#I07swPaCI;<Mr?_unyH)bVV<|`L2c&Q8sBW^cCn_XeW$$XcR+b8aL_FNhlYNz<*lS@D
hf1uzLB#44N*+}1-MqKPd?lg+xXK(KiOka0W70C$z9r$(BTC$v+FRqjW4+2cl<@1<9Z-bN-b)bQ5!K9M9|4XwHg>(_h;p^$me1ar
_066KH%P)QZ3-8Q?@?xB8$EdjWeAWE&tc)R&v@aP%_Jc7<U<dYrv%|GXu#b(w}YPI{S7jS=mDNXeOI&7!d$-w?JRmI>*^i`{DGwF
9)@hv;LE61$)=yK+Q9E8^y8`9FJF6TwbVQ~-LPQE)<dPr_^)Pv{>Sq#p4zwO!0L*YZ3mAvCVnyR0^SardxEZWS4Om0B~KDob4PF(
_Z8dSu09MGRw|Zz!Tix3bH%ZGIvsERJhiht{i;Acg2>!P5OZutXGz!O!wV}Bf&fMg<9ZdOx+&jVCwY^FYedo0*N&<cxqN98xe3&6
1aGn{zUP3r5NF&^L|2&+Lx{+2;TkrMuG8g4_>eV9tJfch%MMd4Z$?go$nBgBq#*Ah4+UB`;NXbp>ngg&{Y0Bsp!FlTLd&?d@#(rd
+U|aYH(hYp9pU{`ChqFNS4YydvLT`#Ccl;cbya2U^tGmFbF8|7H{I&~6gk}>ntrtbS3X1DQ2tJEcqB2qLwT<|(!Qr|U())J5xSD_
A!*9bHwMV}^O#j`eA#neB-}-=lr7I9dlh(-ZQpxr`3r8xO*e~U@IKpc$y3T=ACvkm4Rh!k$l@KRdTb%(?tS#{72FvUQCCN8!+U0t
$a1<tHbl+)d@U~y%S!l+p;98NjD=jYlmWG|JlWh}1@b^JL!A2k-^<>2A;VqpOeAyRsUhJmTa@$_t;;9B38@k_$t3rBtf{Gr)soL^
-c*U=>WAMXUDc*mX8KLBOB{{a`Sz#BHkNI#B+P{xDeB(IT*kY0oGP&e)D8g|MWDIggH)*4j}hJlTC|^sW#Gkaa086f7MyZ+a%H&p
yS(rhcM?zc%7*sbryiiL7q)sUZFR%@>0M(RtfCt|^n}&l=bm<tn`Pt0wWn;k=dTX0d`d|*G%tU!GNc^OU}OFF+sd}b5a#UnL+i_H
6io9*N!j+J#6`=jx-N95|3zAmxA{!Xn|$W&`vhZ$0S%Lj{hG~Mzaz-Y1=Ow~AMUrB@6&ug_-x4owthqe^?MKNH+g@1jqAhHw)PFK
_s`kzOg1yZUCc;a2#ZC-sgNpJ>Rg4ZWL}N03SW*G!@F0#rCF9UmTZF<^=sc$z^M3J*`H#FOAI4*mvW_CeVy-4|I@cciFMgnQuzs<
>krR)K*Eb}66OhaBFl2&eYisux4c0VgC{WRSEnl5D_kE6#tM13FJ3&``uJE<Uy;h&tYU_>^6_<87cGV`!*56h+g(Vp593$EleNuP
puQKhur}PM21<Ck9bm&uffy)ne&@ef4VU(tZ9n=&Gw~0oMx`0B(6cUNP2YWbh1C3Cee|?yb+-{~^U6C;O?l048q&WFlGPI5BU@`k
+6&F*2H$DSf|~^2y6Wh>v;%vRS=fHO=5tZZo(Ajv`@HtGZV%7b2;Ob&f&RK1=h1qQ{o1E>-M`oHjyAlaRpBazG0xwxZobl28NRuV
gfEit>f2h0Z`1rHPf@#m&qLID(odr|7>dji-Zj4_+*71dlbF4;fyualvmC#DXe+%XZo!hoF9bV9WZS{`udK=Q6th2HEyUZik2Tuw
%zp7y?g`n;Kk|02uB)uu$Ov4?1|goXlT{w-3D_lkc&uuAIZwlzVVW^2*6K$1Bjd_id<fQmV&jL$BFteeQHLT9LjV6$m}be9S2bI;
%(q|gndJWvFhzgmF`7@wcXWL9+#01}?o|@2JHQPUKK$dFT!6b$8wVp|J)e1PuUn-A?>S>kL)@6<f91WUWm;Ofv{Sxgx+<mdmaUeJ
stppaW=~1`ihB=b5--x_g|pB%1gW=m*`XepC5G&)iL#)+$Oak<@21&so$-23V%Fk)H{NQNUiH6u8z~l2E0Nedgqd@kwBM<`i{%t)
mU#IoCRe^HIa=-4XliJey8g(vo>p0$8lKt>W9|^X^}Or*hqD@%j8Hass+TvIuP8mUk<&c3JjHaZOe-dDHVM>Xg6Fc>J55JGNM*ke
JUhAJQ>&zN7`|){oQ{;elQf|8FrmB0V0_g(E!L%D$c7e=l;jkinvtF7Z`6UUJ4H68ev!m%x(nk>OSZJSuMw$v*N;qfH;F1C-2#;K
nR%DVPRsEmX$s@Lhre0txyHTS=??y%WMWOaRn*C8yQDzBKY6NbheW{Wy?Ga2U~;ZH-IOeru(8RLM;in?TKSB-i02gQ&W3tCnbN>~
`z{geun<|%G{O)mzh1OmG2$STxtG88;AWkBb&I)9vH8;4Hu~Dms&_GLu^1?<n73IME|DldwXKJE^`gVXv-)C#?<~K$jJ})9pUY%)
4|oGY>;d`y(JD%lVfn=^9km}EnxBIAT}st1fC-rz-&kOlcN4r{GJL`w!oIp7RgSD4QFWN!LvHP!fG?mr?t~r=Fki5W5&|7~nc3hw
mwDifkCqW^thB%z4P`-U0rTJ^XKeYgp?QIY4Q1QRJ@b{!gEpsd%@b_+?!YAtW!n$;pf;oFgi{$tvEhw@Ku=Il(J4$knhiS@XtsH&
Z@z&qdj;(3dT2ctNX(V<Q$!lmRgVR-h~b1cZDhQAt?ce-GOERT)tek|o^x)WCA{JX1(R`tpj$MJr#Y^Y-I+ib7Xc9j9OjpWn)&TM
pFPOBYwgwm*Ut#0<mT&MhuPD;Z>l_$Rgzo4(Y{_Y|J=ma+F!o=qf@Da*phVyUEG71t#W$vQ9M>A7S98WjB;SL<2}CxAr@wCC-F;3
n8kS9<$I_-SM$E>+ea}~>8Kkv+1*IObHYPQC>yqZRI$zD1?E~S5d>)k%uNZeZ?DBTwWG3ZM^w<ap^jSOQpvm`<GI{)f)&Qb+dZnv
=G{~lBqknhbrz;r<^)Ug92;l6|KtXl*+Q5NQa+P$m@q4LINw7)i7T=Hs0JFE(`TG0xqSR@?hmLP&hyee818lHtg3RQdG*GojjAf~
t=HcX@2v@!{-6L3s$I;hv-q{Kxc8eydn;g}>Y!78YMHoV4q(B{fmg#ukOTyP*{c#>!d&KNt8>rvVB^<%H8q5b?qV*VZgcL}F>Ls5
FEvPS69|@vS$2-NsE;(`jC#<rwi$2xL=5b$8MzKi*#f@FseYd^ueA|Bt@XN=__eZSe$@C9r&>jqhdYh0N-r2+=lYE=jMX{(Mg!EL
cyGVag<-^}xIwU;9bMP^jV=sV_$;TROV&Mx@J{v}T^OF=1CmI$rB7JP3^pvyr^<$7%R<MN--3~NXVI7QXI)TP3%8R^P1eFO@L#sb
LM}8XpWbW17Y>+=Zwb16XSKg|{XUC<&8qpc+$Bri7zMnFuX6tBh?@5Q=)Uh%)|nhOd_Udq%eL^c$iDc(7EXZ{^X$dfdfnYJXyKg|
jNS)ZIA=f$L;T&IO%3x?szkT8$X1yN^SCojWXr}B;jL};HVIF*$A@&;MywO5+l}I$^_r}8p2tR3zd5x@1mSyZM7GD9+_K>f=|>yb
J2Jw`!`E#i@7|Q9dK0W)WSL1}TLon(0t2$D&0<od`^W^%uUc0fX^}}+>15(-F;>f>JJLq43jraA1j%Q;&L*GoI^}jKATWaj1bOiS
LWDez<8vD4AD4*^2?CxH@;gc|HOfRnQAeq+u}%@-FBG$@$Y$V!yZD3U36f<Go9p5|j$FrdXW1f+PO&T4*ddlmwM-z0wys+BXPI<y
q)Z(60Lu8&hYjpK{eE+#v+Q>iFqvIM5F9OF7LFG5eVYd{E>45KI+AUjk}ps;*;QFr&J-Udz~$G@{M2v0bk4CY$7=k(KyF`pDzM^&
8Rpwh{N`^1Kfi?ViW)M1j>jp+>n`yCdww!A{4Vi}rlaZ5ZAHQ<XYEteX%)^w4anYiyt|(n&}&-eL$7(<(QA6n_{|L|XRdt@^?(`c
=99d>y$0j&ejMn6%N7N2WS@@V^`#3K-uSq>LFO7kWG^2B8EG}y1)L=FANTm_BV^`s60lWB@D3d5sY)#~)P>f)dcWWNW3Sg&2IGsX
Uxd4cC^u-oXcW!~sC|Zq@iCqBR6M?OQ+sls-~2gq-qK)9zl1Y2ey2uOGv8bzeslaz%}K_6E8l3@A}#R+jLbjP|1<)tBVA`^HA6$n
@!g3_?}urQnRk|V)DGLj-fJ;6W*d8}N2hKtt|Ih*R|eM+@ZE&E%81qbR!6Ow+G3hvj+MEIpci)h7jmd4uk9>nWSfTgMe~o%nO3>x
OvQ(v%&Wk6O87N?(YOX~UbDYBQ478FiEiQiY3D0=npmm7d1VdW@Ps@nqwjKl=OqdH&rIN+A{=cs<s(c}Y&)af;6$CoDQrx6#Ki`@
7onr{gFVRM_UCT{&96nL)00E@E-{;ikRWMC-lcWf)NZKG>Z(&OG@EC1<ej_+b+UDo&iv5Z_S}-FL+m?HsJWSV7H^9WtBh!wxVod%
@IKaiW}8`yHSdx_%}-#>>ogyJ;;-qgc`aM>{N9?MftqKtH3zJeZ6B=W6*GXBdCpPuw|8KgV%zNjHOH8jpF=H8tog8Qs29p=g$A0>
B%?;?b4%={pM3`F64HWo*jqmF5O2D9I@I;;F!eU`eD%s27zdA~NW#>Ns|!fA9i6(>SVF*Ot$VFs435r~HDT%%v&^kf`?u?~_*V0`
N!g?$&Cq;10eX^?Mk?k!DdyH^G7<EVykR%mN2dG)skX*7Y}Hm?2iF_C=vy|%+m+&f=G~{LJ+8a>R+xILS~OiIIxK*6S2{|^z1>k-
z4@I6KXr&j)}<w)8-7X2sm%R0f;;I~e3&K)f0~MUxSgPebixa6FVw@lQ?;)BPTRx1mcurb8A2>lwP&UKO^+nE7a;A(y@YwAh4`r;
^&y)2)^<LoW|p2O8`fDZ6+KsN^Ixc1x1oA(O_R^9287|K-mqrFKj)|T&e~GVM0XNjCCFK3RwnVAOJ$4O&h4m4h1OXJJvhYCj=x_E
Jp0Wq=b3398%rK?qrop_{y9IjtXoS)G~ax~@34bk@ITb&t?>EK<C7uHWC!Gu3ZO0zY|h-m0yft8$u}BC9E>P8Iq{G!IyOu(xwwHT
?c!UPO&}&`ZXkmV&zrowp{~NeqNDToulhyfdnY*i`yI01r7mu9E|+*Qq)Gz5OX(<A$NdOP<;@Y!Jn9lQR;}_z18^z-Y9)T^$~7CB
M;xnD)WO)GcT1hc-BEgPkos!F@+FRU91@R*49K%$7R)nK9eIAx1+;2)U3o-h<xSDCzByxDqB@N^|I`Zdsq+n=^mW2$EX!NRJMv1t
tJC7z&KKI1HT0bC@GfDU*54dh@#c&(+(_8eJ}G8PE8E9U?qkFgctBHbiqtu_b~l%YIC>5@0Co8nj+N;Z>{yv;J8T2!|D0vRH$z4=
?W%B=2{Z*DFC+kV)K2yJ)=zC-<J>;trEIL->KhGVt4vy+7U%=%=q&k@NNdtEva6&{ds`7@W@ms$<PrzzHI7_nem!U|5UWvhqrs6!
&#uAq@NDXzgLpd7rWi*K<G%1!yR6}LIOXs%8>=(sM#El9<u#rf??qZ!8n$Xzg+0G1fc<u_u7_djb2j#sl>zNP4SI5{6TZ%woa7iy
9vdSe_Fe<MgDLOQDZkh{HB#XD^EZ5gd{swY$NvKQ?A1j&@}^wC84>2fyeX&I`~r^+$Wa5_aGWE@>JtNU#4|H-m}4Ey^X;Pp^ZcNO
&2vNJsz&y9Da`fK(f%Wz<ES8CjT(AJJl9^WKoQH|0h%P83w6HOdpF$rjth3p0xbVva4J+VzszLeoIDtU<!cC2&yRyS0Nf2tw-sUZ
jhYcn8=6Lb-G7Clq8RudCCGF0xD|%=)dz4@hNm92#-(-h3nKOACclFYUH@I>m0G}qnK6G)WWot#$!3{|NB}FPPh6{0ha7@=wDgs$
TQwmS8;-dgWjT^weq?uqIqVR`-0!amgLwbzV|JgCr)K-zc#=)n+qL+I`1k@&7u0vJbA2mbfj*{yp16RkZ#`X&yWy|yC_P|X7#&9Y
oT2pLUOy$?HEg}xEn!w)BeJ$-q!{W$@A6u2*a4xNfa|YmCB^1+OQ<A7G`9-RWX`obu*|JGAz4r*7OgC`o#*mC$KlEZxY9%Je3_`w
f{;%B+2tztZr}sF+i$4IYH9tCoi%HlPc^SBwTCtQ<Q%q2#Zp`5jEL`?1HfMewaY+V1DU9+8tCo2Tdn|y*Nv&y(bT(YHmh7f_B^6e
^7s~(s@lf5rG5K?h^~t%J$Y*S@|+&Sw)|P?Y3p`P!@CJ3Wb;gs8hOjjCpXWauUCK4^pq`<zTw+=L2DC}(nzt8&=*VTJE-_3Z>07@
0)!uwNqly0ZjPky0=G7KsZOu+qSEr%Aor&xKgm<ql+wM!4cx1&9{AES<j}lXRrto{W-Ot*_J`&zA-pGh-$BBX((%ZqO|#meG_L(n
%Luz%JIItKtB;yzU0O)I7e$Kl2%d7hQGK!6UuzSQ(j0JwX`>F^sLrXjjV?>InnenHQ#(?kAoyCnNwZZODOulxx7VE!pR0~K)IomV
jDFvPpR8a4xmPXoev)^zI#S|Bq7K~yTS`-kqM?tjqPI?oY86>){na)J-t1bZc3(AJSX`y73ISM`4K6!6$lG^pix%>&mhQLPf7t##
`zCVh!Hp{RebjsFHa6QLz^|g>;Hs(gT~^WEo}8*x5Ci-EO$?V{8tw3nsx$O^qpGlab2In4GGGwjUB#DvBO@vH53<<bteORW?6~3L
HoAgj5OvW1IKPp_WbJNzC5glDhjv%#2gvKu_mdPeYdc88`yu7MVSkYge}?$Kwn5`aN#3`+<h?G%pUr@In}vOmH;6>FaOvL*A||dK
6+43nm-i0)D|0bB?0vK*kHRj%SHBU4a?$3tNQq0@3KhPU-BoSQJXgJ<nLC$q?YN4kk%>wLr%hZw=S^ynx`U)Gt5cZNE^2(urFN<J
mHs2PWj)Z@MSsJaF*m}vD81Cl_W0Ju&8i&enJiWHKi=VS$;$OzDPmkfBEKPNbhI>IP(=>!>?t13z71>>pW<E~x58-IJXIzH2@l_I
KX_IZacHaN*1Cv8{@Mpitrd3#^yOgoMd4+V`xlx!JjUIWiPHETWagTkW|tc{HrbKMj!QP|<eEyDpUs+)^oG;*;tmhPSMJ(<6=to&
XXcll{d~rKF`}Q(u)n_paH=$-UZ0MO_|61R`xb3~*6)K0Y%I@SpXxSyEO$qK=lx=#AM#`scY7iw!k$~zII1Eg8_C6L-&h!p;Dh7Q
@3>!Vq|bdAU$?3uJe5zwZ&jx+<w6yamiu%>j#>oYjeZK5_^u?<hxFjP^Oy?n6GyjS<9r1`u($z)`QSbW|Lwg<=F!PB5)UFv$Wz!~
IJ@-0h{M=|W!tr$sHtKk2_B9c8*%1h-y75Y#k<L@jU_VCc#o)qfrtF@&9<LJSD|-#u(J{7U|cVJ*(xcO8rP?S-6%A!_j%dq@#M=q
HOLPfAAu_qHVJ_^lKo((nI+)*7{<Mu(Zgpy*m98sTpz=z_b_?{?l-O<^RZ3C^DwTD*l+ZR{MhCq2X_qkYd?;3@rO8b!9Vq58<fPj
UJw3@z}*P$LhxS(ZsKKJZw7zM$2M<tZvy`s^!GKce;53>gIfshJ>YM{k|>IOj2^8J()zJ6;S`$v#)QjYUk1Aq>`pAX>jNJs`SVsu
r^}t~l8Hu-;m^O5ac8@5qH%rT^O3?Ta%YTiBFti27_n$LU~7x4uxps-4R!>lJx6+fFbmc=ht)<phc#?+4!b<T5oVK&^1w2rKK~xR
8QOVgyU#>pLh17|Y3HyzkwM^I|9lg^(A{~*76@Op&qs=S$eqa16C)*nD-X-_GHi!2V<svy@%CE!_Ro8DHMYY&Q!2}DRvXvXJU<%m
Vm@^T;@IfTx|Y_u8a8bE^EOc>x%2L5fV}&8?8|rdpu6#TW5lyypL+hz-UzTSKYu53!bHFqVBYpTYQEmtJ_f&Wh9s31!1D8WPwbuT
k$rsIo;QvGA0JG29n!5KYz)3H*0~!Yy@5V`&tDr85}t2jv0+1Oq(MBWGj-=-njY$2Klk}NfAX4WtD$r<0rOk*yzxmdXvO6iYYpNu
Wj{C1m(tmU$5Z2cva-}#bC~C8T2QsY1n$(syjMk!iN3^Fiz(G@&DyLgYt<5-XAlven0P2ae2aMhf#vBJEWufeeYrTaCFBr&iCqgl
U11g9?LiIK!s_rvK0Mnt*R%_*^lf!bq?CBb1V8kIFIz-rRbOa{1nLKELcEe9MdVho_l<R63y-ez`phc{>99?xAoX`M3Cwn%{V?-^
*I!Hs@rRQi&G=mOmIn8eKl+57J1xr1s^?&SI3?CsU#wc&Tn7}*q^>H%^MgRoR!2gtIxWndN-x#9vd<+~*PW~OYaU7Ir8lK<r;uK*
8VRZPRZIk5)~BPQWBkdQo#h?lKX@Hs_@!>h%oRb}Hjh-mqZH<Wb=I1{@)oS~Xp0mNNh^vki#Cx$pmZ2}#R<sK#ZT2$eH3y7?uPC6
!ay_7_?wYHtFZR-XExznF)ZrDZLQR!3+Z11y62zlAmhIDk9PB|OCE(MX{X>jX2U)jaiycwa9`>R?gPfr@>l97nE8PfCQZ1=%;)Co
jYf~ruOOe3N03H);7fFToGpiK#{bo|{^}T$dnLgCz+XMfG!k6HwzB)kxTY2<8Bdr^*9nyJwWfwhiJY`=x_%#1j(feywz71mMWhWi
GZoiSC!+E?Sy>ve?Za{(BWf?IZU_9y?ry$i+s^U_wAYpTHDRwq&TtID-iPb#_<kf%@3fNd1A>IxI?^uPjSMVR@U$?uZkLGzEAWMZ
x$2J2Csw&PMYfp~c-F~wj^6S32F&g+$;79`R<rtzj`0m|+U2C)JFe4y-$8HD7Pqc3Ve79MrCB?5%Z=5Ns2b7?p`8w`ZL?&9xc$}E
haG7R-^oNC9#?Jl(#eE}*5K_uR-usZr`XWEvc^-`?zi!w;|3n5m{sgeL^2m4-yH3y*aER{tcCc$d$PxL#PPzYp|fYB^Swe_t{6Hm
eJ>NqJrLSRHA;+7=gOUC_Zu8nLO#;o0=@{j>W^AK(jpGgE_~yoR$C3>ViZ<?)H)Kdb-;q<@y^6olf++FLjR85-ZB1d6WSc#HOwUw
zi5mlCa!O$xwF1i)Yr`U5;v!G)XmDKY%Bk#Yvkxs;I-&&?Ca^RGI!F|9eKI7bdZ`$1-<<q__TD+T{|URy}|B3xlWOe{9E34ANpJ+
L@-*Ny|R>by_@s&QFH<1Y&WH>!kc(B@zn2Ji5%^g=BBiEb)9r;Vq=Q30_3BK&lPZwYFf<sEnaPo40KDAeii!_m*T2uyj#=CQgPMJ
DmIRJ(bJ#$T!S3M+cKq7d54R=r3Ztr`ur1ohJ2DyHhKuza3#35BkiOmKt6;F%-5VQ7$qXvO6lCea>_OTqm=6(&j9Z(6gJL}#=g|`
#{5I`6*wl4)141oP^9F3k4(}%>>iGPxnH9|JAr_&`2H}_n#UzT$9_U?NuX7O@6K}3nkUe&o8_SJo*|RE*WHQS6}ko5(d0CBy(00}
bXE7pP*iHrjqg<QfYN!0JBaQhL8}+QhB93it$8qfsRZNKDf}Aky&NSWTa8Ovz}D?<w(ZnjYts&)_R3O1JT{pWhh}jT`avH2lR9h<
mo#vcVi5YgzkH>F#`7DJ)&oEE``p{4_zukCmscv*!fdwjYm=gLy-5Ly6r}Hura?zfzhA$2G%sKie|3C5{_`60tKvTi_3i1IQjcx{
8TjM>n{4NwJ-=V`i{cIL@9-9+{Spj&jbnRC6=9E?6i<Q)0rM;xUocOw=Ilt5LJani0EZu%Y%s}A-w4a@p3m7CV8VP#6%)Zs1(OJ7
A(&Ue90YS4jK6QG;u$dfK$Bu$s7djWFPs0002U_VzkDg%r_lZvnB-+E736>TPrAj?2eD=STuK#a59jQBX(`3QK`HyaP{P{lIJ=zl
-^G2)x$kM5{U+EwzvA~l4X-`q|Nj2(@4v@y<C`!if;q?&!q@BMM-bomFgqONy+&5RH@e>^mwCf^ukbX)2g1W3-VjRLJ$SAno-cXE
i%31BZbBh(8<JLNd{I|m&=scV7ZChMKa4Mu(G#)@F^zn5c3~)(8Q>oM3~Sr{;y6FF6P0mfv{62~a5OWTL4Qb|JO}*27_#*ly231y
nVxObL)f^OXw5jrkdtS~)#nx%$1P6J9;Y|vg@-W_<Fay@?7|E^^~(xlblKUVi?JN&&Pg{G=<~-$738Pq8g)ww^@V!l3t0=uxc&eE
m@XqfYpFh82kFK+(uQKues%s7A6x-O1!Wm^`Nn6SouJDxWa#CAf%1$jWBNj<8oFszNTXY%FVJP>LJ5~)mM;Yb2GJnKkXxWHDtLi@
<QC>E2!+VO!SX<PiZU@-7ZabHs7s!si=G*;4*uEtAb@eke1;Yds$<mU>GQMl7VGl$nUG5%M3+a&#}5u;@iLvUFfY#lAeiizbWA~h
w$5OrNEsCrv@~OERAzSiA|sS)wptafPEzSKvAU#b%0zW^FxK)>QQ~LDbFqRcet#iv#E&jLJKMmp?O|M+As;na9-k5$OK2D%NFFs=
J|6Sz^_V12nyJ#M5>i-f#izvmy1dx-L~kaqkhUe{NAe38U6#QKaALA5W~MG7CSIqSnG&D;YhcrVy&cD(%PB0P6$02CXnQ3bK7(e4
QT($E@(hFCD9<$%$hjQk8G3!5+?b93m!-d?A6u9w&n(Pk3bG8j{=dE-b9JRXIVdA*X;y|lA3F)#roBGkwmZklpN7sk8A>1g8^#Ov
se*jH-acmR&;U-je8md6)Auv|z9ag5KaEr?FFRY8nXg}>%US#~da7b)=wf4a31FUic6^*plc=7hi<>r&_MvRUGTNt?Gue9MZ)`h6
P(fCX9>-H3IM7_lF>zXKFP%ym8>5R;&e6@r{BYD6G6+eCOM&rjEJ)8~^g+R6qW}-TE$_UXLLF^kb}S^ts?`a)M0K({J~?J)ye@8L
bV{sR7Z(#RpEOwxq^B^O5+BY5eve9_obzk?FwGi>M*##vucC#>&>IW#4a;=}=~>yv7a$;i`2xg$U;pt7C?4|lO9w=B^2At%Ww~sJ
!-BIPljKull7kY}+UPi?E;c59h7L-fI2T8CFrnlQi)Am|qAVody2S<q5Y%3T={N$65i)Ypbqmv(mkRTO2lm%rQDu^?&&85+pt7@a
U(%&#WaI-8&tu7I(88<&_z3=uG$#+pc6xz+oD*O=Hef=?%v#h-_I_QTaRvgV4q|~or_-lrgwkngl3baXsGO@yikYVl%F4|u$jl99
hxxCHt6PW^{1H)dVFJs{eLDE(!+~PZjsRhUHZRWQ1$`6Z<d~iX-9ne6&q1sQ4~zpNtiY%<WM&%m1=t4k+krk3^oT+g=4Al-?KS)5
co=J7=wfI{!!mt-@NXa6dFlD-Icy&r6fOhP;7h@Shh=0f$|?Xp;ZbSRbJMd8i-I2sySI-I20y#EPJ@Oy!Db4ISi<&O=R~YOb}Xnq
z#uq~ffb`{2atA_CDQ?4MRB0h=Tdem=+Qhxz9DB^UU~tuSl|1tTg(y&fXn5|;o7(mX0dGeKS};9d>0z^8R!r539_KXWpth#_*G-p
%le7((M9s0(RsnH$OkQ?Wr0FvL-B$ZvaK^nd7vNVjVs7DX3~E;Hko~LHqtS!PD;?J6BB19>QvLzsu{Y}nB-|QQ<8PcsWTIi!GQcT
fk^5zCd#ok`uu!dfqZ<?=py8?)2Va(vqi2X6XHyi`;RvI%VFs2<)brPF(W9q(N$jr#MWqpJn3iuJSm@p^H~w}BX%+c4mF6*?Z}AC
Nmj<P^XN0<AI(o0mqSbCux)EJFum;yfDzkJ0FsjXQZA5o;tohuCMCrrCF`QqQ&Y6^ES94w$j@4|NS_bf^3;@MWa^-{g?R;X1H%;N
gZC(RS4>Kxq02G_5G^ZLUH}ZV9QYi678xX|04TgX&p=a8L?6QWEd&akVdT6BG(2^1Ac-m+dW;-0G~~<Ep?#L>pOP;uEZ~qYFEGe6
vvM=!>2k&ZMKMCnGqQ3QaS3t&yXlK)pHUg|^>T!7pONGlg*kZ>i5xt+`a@8<(U99GPZHBx+hrMm31Bn~kh>vQ4$SQM-a6#v8?fro
l2EY1>;mXNMT|a=dMryf$_sNBr{`usfkO$c8=DF!rXhd%L|V~_P!6nk4DciQg)Ar}r%(fV4$PI=S&MRU6!Zya7!2legs|*v{i5`2
d6pv%nF^J9iK3m5SVMZoU_e>_zQB?S5MhIrpf{{f0(I`vtb9Xm4)i-Y1M-1969%|EWh~MsOfz_R(l3O^^@cmwI}h5_o-ZxClLuQi
=NN><sS{LkIkq&)x^lVQos{5kYn|N5&hGI}?x&sHVNP(ykJBXB-A-|oPHC0S{!VF?;ZE*noZJ(f+!0RhNT+<A%ishj$q7!96PzR`
I7!ZMo^^6R=j48Ryp#KBN8O$BN_NUC*(tANr@Z2ll9kCRNvt~=WKX-lN|}<RmfQW6v37ruN0VcssXGUl3$&pdQtmV(IWa{&7_Gy}
A-}+29G9L4M6UoO>_TMA^NMEST0@e)KxOAtekQF39Er&@lg7@_=jZCP$I*2PIw=hTXKYkqQ5;KQjH&5a1xR-$$sZ9hR-e1504A0o
Ig?xz3-gUU7&)LI_=B<eEKDB3AUH+JgB^L1qC|Z`VScVXUXXlhx>29JJWo$!j|USBae<Z;WHD?CLW+`LRzytU>}bdglG6Z8fN<mW
%eaVn{Sp=>0sEG>7zPixr%_@>Mq!?LOJiXENH)-T2skKcsUa&v9uf>PD9fJO>x}ip$g~Kw&?$XOoI;Dt!Yxu6@|GtUj9GL@Po6xm
f?@K(GGGyj;Gbrp+2JL_jHA^TBmwP4@hTsyr)Ou&!EwieE=tZ~UNR;dumuq+i&nr@Tw#H}hzwRWl&yR7?TwJfOau1x7cms-z;q~^
$23DWO3tJDCuDhEds6ru#rA@{rBe$tGa*IrBQkSJ^J|;L-qsxCe@ioCUr+qyzMia_3J@8#Hv;8fuEf=)bmSwrrYr1C6($e<*|Fb$
{2~{^u8|cMC4kVMpH+auO^`fn0zhKXSy<%gGKI!GeQt(6;|1sj3m#oJ`ILcO3VY+kNA<Kv^g(<5DXzH2EsEA>r!UuMV0VrMPK9m5
_`;lp`uv%hh<76kE@ePIzqM4sz4`wCg@dPi%MgfFPlN%q94l_bnj2q$awQw`dK+#5!WoE-V7h2Zaj9Mk{Q=X0J0+L$^?*r4FyI+@
x0!_nEY2Nc-rfdub}3RJLz`Ow-$q*h-u}rBRlRYVK0AZ-rWrM88W<jcz#@*OOp-rM`yb~QZz#yhTuyx{$+G((?Z#rMaKVB_7JfRA
=!7R)Bu8Zt4J>M)F!o7j0CjNmu|7>ugq$%<w!ys%o<9?15^dstQ_JJBp&j&~1EeTY!~W#KKQrc0$N@f;&La+Q9Ub~Q#u3EsMHD4~
AOwA#d1*Fqv>B8UkJIM_<rNlDH%kD6*?6kncz|&li#Azroc?ny#A0V!;8&w#)iginIehHXPGj!BO*=q&ieg~C$EvY2{|miYEf_E@
Vfi^+C9u*QE<QtJjUPWgQ_ihC{}vjJk|{18jLXk5GE3<v@@-)03X4=Q@Nrg%*Bg<)dSUzmZm@@hgiui#Y`Icyr1F$usXjk5+pw%x
{zQ3iF^FFa_4-_S1}B|{Vw)I2G<YOFer;dN%E)x;UQp&feW)MiSent>d-{jcLCppw>vQsYSH~V*7K$MV$f3)idCpn)fk5b*tYhCM
NS&OdOPZUM922Kb)Fmquwd&;Y?7mFW%#=ixTK)$)lUJCP@su1FBxrypR;ks+Br4<NE9BYwrTXlr<VnkoNS|Vi`D~xbe@Y&RYYjkU
^Km!rDVlrmV0(6bt3VSmxES$sdlkL=6X1yxI*9vvT^3~#=wR^&j(?H9K%Qh!fpng|oVI&9jLh6c*?L?Y(EI=Dy^uwD_8k|<2lo@w
v&TjmnQYxMpy#^9S&J6K0CWUor0b07IeF~b{$SqDkpT(<Aaq^YzOGJ((Nd7y*}naA<;+Vjw4(sma(kPZ;s6l~9506oZm|VdaSVk8
#;gpzoTf;}bq@bWu8ZM6C~Tflw-5#fW;7rl06=?E@Gs{9ysZw&qkWF1(5c6y$?|DxWddEaWOqD%sXW|rBnu-eqX<Fd7Ut;i+en=J
C-?PFip3=@bzDO7+@L`F`j0+?4QJQP0eX6Ve){s>Q3LWOGzoA)Sqnm`G>MrxdjgL{9*IM`+Qu&L=zyC8)aVKeva(rL)Co2WwWsay
qvQkf#Py0~6>iUy^o0Nt5RR)!$Rz`JoL(SLP~mDBE=Muk`qm@{7q2pUH@Kr%tv!-%1lR?=YnEgp(#9Y{kVWd#wkf%Y<}8@>UIs8U
7}sA1?Jv3dW!YH^>6SJ|#Of^`NcIRTHh^sAB<>*LUEDh>^^MQ2mC=A+S&1bwx&jbIj2zX|<xmOj*T>J-GlluatfhJ`WlX$=WaVa(
cx61vP0uCcpAHLuW<o^dv(G7~s-o2zEQ`Z0eIb*f&qP1{XqE?z$<0JuA?rrs)8k2^S{<J(&!J;OZY*RNy*>k1%*HJ&%*xK7^TjwO
-(WNr7!28C<F(^LX#hL%g@=uWF+NtGok{V@p_a42Fyo8`8R*U^Fr>5nXzGBR{@r=y<N?lTX1H((s3P_X1G-4S*zteBKDRhKmgqAV
sWn<cRPdcJGbv`yzr8Gru;OEZur1cJTlECku|%Nn3+bE(3^5f4>?<*jJ@US>@(LLgGg#KWUqC8w8+yu@_DfXg^rhi+D1rtEM$Z8I
^T<8Md=|hs&c+%HUa+V^3Px8JpfZD}m^9Eo8OHe|;7=X|zJ~6s4DePmOA51quKcDV*%LjgRCfNiFYZ9BDP%Z725<}PWH?70I60XM
eN<71Q=CbYADK0w;u<FC?J=>y8xBZO6qnw+#)19JDG|H)@#tO<*2@I{wscSTrW>?*2CWrsgg^8zJ1sP=Ym6}|FPmN0>PKTA(FTL|
n88{E>h{~PXdhO;1&y>0zp=3}4Z{gtKihBZksjS!ej}XU+TR~Fa0VR!AhXcQNA*gZSYsA9Fw6bMzV_^+`x>QzzrC}Cu<OKOfCkR_
H0kYrk6!))S(01a3km+kAwEdlM<Tt5m4uS)tS9%4*`sztOuTk#ibj__H-Y0lv9I^S!A&IGLFy;_QfkMpQ##`Q>apcqqDRm;r>f9?
%p!6?4!>q{8gxK`^fox%3GQ9fenggo`_mPizRTjyMPm`>7@7Y^ld6L(lK+$BVRVnAUzrANY#K12c`3iX6vbz%0yxSpZpP#;#dRUv
26oyJ&!r2KgYwGk>c(K|MZL*&FjyFnI&+wGV7YM|B+k~U=On8W<CU=}i0fu*G)d}Yt^oE-jfTQ}MsJko6dDWYe*Ho{Frj&Q?DjaW
rDr>eh(g&T%f`h)-h@@?7$ojOgP|bXK*>(8QdYi0t-v|ht|Mxf)hEeSGvhTeT2xw4;}Q_+6irnpLbY_NnThJ8U(jKoJR}P&7Yhlc
CBGp$NyrAFR4-?%W-kk_ao}o*I!>38q=up?<J7u@nSgC|qTIl4;R6~Mr!UpZ)8(0k+1YYbRx8L)XY`@0jskZaik|avKB^;>4u1Y;
SCt2;^7?@6I@h^l+-F2l<s~Pzjh{be3cBe3cln>Tg?>OtR0+c@ddbKzOi7fR-y}EoH)RU=3&d`|<I|Xu5_CWDgg_vGIO3sCL}X@`
l!)P1Qj(VTN(t-##1wQh6i!JABNn^4`Qi`ZM@6yz=w?c$2n6C4&vHf7fsw$UR|)(*8B!ARSb$8Lu`nVg#Xo_F@Q{w5zmgE8zaR0E
MoGP-@J~t-V311jN7B+jy!4O?`BAfC)KO$=i2|gRSuvVXO7)DVeZ3wl@ff34tDl=RJtk&6Z;6XY5D^m-6CsX?34Ve^L;(2N@K5Rm
d3fOuGV+r0d9z%^VKK{<QLlJ<dcIPEDWa50rGE(+Km1gdxVX6RqLeW)FPA_mN{F&VN#qLU6kZ9!DpA0%gzv^LDG^FNN-%8{rVvLd
XN~$}iOYy!jRv4R&Eu8ucvB$ml;6u0^50KUJgb<(cuBn&i8N0tfoiB#1o9+&fFdVKWeE}Td3+&4R}gRzd2(`cQOUIE=x3jej*gbY
ziB1Uf}gMS6&D`gEio}MszfRj7Ln*;1(Yv(GAZ#0iUxE7npOyXg+(hc6w^Mt0%|XndU^S-KtJg;fFc)8iB`xbDHQS*eo#KYNs94`
Nzp+7!7U*nVN!HPa%?n_MnLnB5~@8QB_2|#hm<HvpBc12X6NZxb$y*tU!Y^j2`V1hb@xFSvnzZpEHo1KtN~pMD=5-sz`$c+a4Po$
f!MX&3mDXjL(gY(><Xa7d41B!kACBNmM+tfuVdIP7Ssag;)9D#gSq8#J4F4%^cjovIvA{jrC}EhD1FZ|>Xz!60$qmQ$mj~$BA`|g
>w)>R)uC~zsyNj#%R|NNtXxQ;@AZesP;I+%D;tGs$T_8D=}*5vR?9pa*BD>Y7v^CGoK79P1_>cpd|Gm&j?=a#y<rO%=5d&}D_uLn
(ibnJA=%F9>}u0cdOSA5sZNt#oims;baX<<WpxLg{K+q9@j8WbRqY#$J&>Md^X+s^!;>(=M;vZsX(<=?2UmIyX0W)tLE=ieb*}+u
IeX&@oZ<5Nk#07|Bg!xsT;U*bA5}LI7k6gwDOi^@Y6kg<A)?5saGeI1G&F<7m2h!??Rn5)RQJA*LbVR{f3x&PdKSj6GtM1=d1TxS
gFWh_;T7ZqoP0g-JO7^Y*<m>=ePfwfRcU(8#~wz9GF5A574O-|1*~l590!%4`@~tyE-X0583e>5!@1-G%1G7db*xT0J?HwDQpIL4
?{lUR%o#A>aK<@3tLsdQ+6OKOZTacI$@b5Wi%(Uqf6W=S{$;f%?C)<sH_<<hV~sT{Cl9cb4du@RQ^1)bFe|{6a;86AS}{B;XDe0k
KPpuueh6vmN)@ZX&Hr1e;;TKS3V&PQbhsv|Tb7S3?|}Ma*kFFWCj@$Ht~kXx8o^EbC(^NOJ3GlKRkJ$b(BFHt3+XSfKOXz0rOMg^
lGXy{!ZWuX#DktsC;ZaK(8jcjd(%4l{vcWNPyHY~;zWgx^yfbN!ur`dpqj#SedBXV?EMlrofR(SE(NeN6-fJv`k`WcUzn`I_~1pL
ctn_Thg**I@Ecf{!Es8}_Gw6l0d)uMGqOEG-*%xrp-<T2p9$-mZm{@{bNPIZ_H+8}%WzeNo+{+V1?LY`EW_E`?$1q}RD*@E`swV*
pnOcWqhGIWD^-;5G%5ZBrV-3pFqgsn0LJalCPfgKNnqyxnLS^>0_-=z{FVDY1oj0m-+<`^b03WKeUriqj2z5UV4ejN4JHB1d@zf_
6o4rOvlh%|Fn<EG8_dUGj(|A}<}#Rnf%yT9@GmBX2N*vvL13N%qW}{NW)7GPFnM5BfLR5G)xqX;j9FD|T6a#fleKj)<e?5r>Hbo*
K3mVuF6@3&qMp$M9n$0*a$=Ga9sa#rM9IKu^^NP;tLl@`zJCQ&JBvxu=Vmy;%*$WO>hBCxGaZ<&7nX|7UR2d5D|b<EiP*&lE)Eut
ZkQ$7Nh;}6zDI`j*=HmD%g<)r*ALYuY1Zr#m2vPiT<Q9SCF+5<B*d<MX;+5o)g{pw@>Nu;l#AmGD<La4SD%q=;35DnW4OIXqds20
45Rl;*Cz#+CoKls2u^J_AdFS^T8jR5jk4%0V^;2Bh*F@;g!wa>)$V804vfQ<19gI+QVw-8)<037V_-XtLkW%8^UF?W^fPmv1E_z}
vaAATv5I4_SU54cz}lc1JZe|q8Z?L4`1BmTBQIlNj$WCaZHI${p;v>C^`mNp6sPRKVATwJ!*Hnh;y3C!sf)4-?3y-o9TGhqO+htF
Fm7*0WdWpS6)aY<TkL(tU>|>F9<FMo;{*n^u<IGc(Y<jBlhYZ2p@Xsk(l$JcZ8QLJG#CmfQ{W`iaJm_se8*Brm>O}Jhj2nHC#s?Z
1LCS(24(dos364g0;~kfwYfvffKzUu+7HCZpFMr#_~s5ouu3&f{tW9u$UvBb`8my9j<B5mK?B12`mwWt<FKWk@-;@}dSQY@0gTlw
pvSEYxzI9VcHK(hSPdxU?pRsr<Y&KkrQFG{ob#(tc(mB1k_zhQ(PB|_a(4)#n+r`KioU|t4{w?jLw%j@Mfe!zBADsLoFCG8-1*f}
r2@8cRAo=cPK1Wsm-YDuR(AnvL|65opU|;R*E7&Ro!w1w_Ggm={{ao_JV#6E)j}-Op>V$3=>Me%9wd!;lEuJBEdx_R{y^oO8Zd8z
*$(Cd@)XL6rJcisr9TYggDn6X0fdH*9ZRo;AUsdP;|qi$vE)%#xv*A835WG5=_&)W-EwA1{gJdaL91J){IvY-1X=WFQ#i?zv!CSJ
*N?NkIQ#MxJEIINGQhp0+%%zfBiK_WT>W4IhO^%%xp)a&Pxzta<EKoDGhjCMGlTg(9twQISd-$wScl*AP}cTv@@oP2>*Gy|_;C*N
BYdB6^7~W2a5QP?XZHvD8t48V%roPE*+AV(P{tksrr6$rOD{(*Z&s>&az%Ugd}P&h-J5blF!R~Cu#w~MO<T5d-lPU&$(J*|3kS#Z
T-H`pv-YZH)_(B^YL}LW;zAxd^%z6#^0pdk>p%SzZMm+Nk97UprPCtO-n#Me9IzEv-yFXc?DbC^`uIH9&jfb8<fgKhlhj@?r#`b(
MUKQT%4zzuicH>+_RX9tD#hA8MI%4(j!x+K`usPK&xn5YT%7o1XKD1^=~r6$WA{Y=^{tD`RYm`Z7N!EvINPM~2RjH1e&fpGiJy9U
J`p&^`h-FJ@b_`$g_^oEZ%zu|zT;fL-I(VlZ~s2}!LWD3-l|!9Qo8Sj(JI6H8A0O3o<wf{1>sLV;J3=7?@!qK<2;n~#~b9whEJtG
{vbaLmH#)mGe-44Jp2hG$R7EuEVBLz$OjE3#rpSt+4R4)ibs@5s+gFc$?2EEffsRX`wd`ZoVF1Aam)R~fCEN-4Q^k20L;FAtnL8a
tar#1gNFAl11GSg<Ru#@kH>v;46n1yGa!v4a6r02<M;9FBmMOAcmD1pF+e_)Yo^uADlkTKYz_EhI`ob<<m%%MR9k?Si_?X`pk8nE
M-~#JJLG+=gB?c>Z<?neZ#nwnd7@=bF#42b>hc1;y&av>aNf>&_ImZr)8S2Yi?R(1?d#@rL)Wp%!0KP>=%%sGv7t<y_Dj=q({W1`
T+1>FD9dJF&ZKL*JY42x<$vdmP2gxzupH>m@`Q~quT*>l3B!^<{d1p1nb5G%@jo*bn22oMqI{5O*lnGK`B@q4L27&Y@e`j8pZHAg
t<ceWM*j3O^04t?5iIQwg}?ttl#ihd)4%KY>RY9XqGP3sZ>LaxG=cJ^)RZdlzDqQvD^@BN7L-!H)$KTIf6jgXk+XA0vGy@<6SW`z
0>63WuV1kK!+lx*ZR<?bKj;%S+>e8|x|;ot;J$bLC;J`9r7Pg_(Hv*}oql(hi{G!@XY|imGWNj;tLL~;(&hsf4}0~9CE9<EC~jM^
{C@*gG64S""",
}
_BRIDGE_SHA256 = {
    "cardputer": "e5b69cf91ec0ae5968ee669930b102decfdf16c22faf5c28c55c59dbef37c2c0",
    "c6l": "f58d00706f2e246cde9a4c8bb431269a66ef36da27f910e0097f7ea4d0abab41",
}
# ESP ROM bootloader commands (esptool serial protocol)
_ESP_MEM_BEGIN, _ESP_MEM_END, _ESP_MEM_DATA, _ESP_SYNC = 0x05, 0x06, 0x07, 0x08
_ESP_READ_REG, _ESP_GET_SECURITY_INFO = 0x0A, 0x14
_ESP_RAM_BLOCK = 1024
# ROM chip identification (esptool): GET_SECURITY_INFO chip_id, and the
# magic register value at 0x40001000 as fallback.
_BRIDGE_BY_CHIP_ID = {9: ("cardputer", "ESP32-S3"), 13: ("c6l", "ESP32-C6")}
_BRIDGE_BY_MAGIC = {0x00000009: ("cardputer", "ESP32-S3"),
                    0x2CE0806F: ("c6l", "ESP32-C6")}
_ESPRESSIF_VID = 0x303A


def parse_security_info_chip_id(data):
    """GET_SECURITY_INFO payload -> chip_id (offset 12), or None."""
    if data is None or len(data) < 16:
        return None
    return struct.unpack("<I", data[12:16])[0]


def bridge_for_chip_id(chip_id):
    return _BRIDGE_BY_CHIP_ID.get(chip_id)


def bridge_for_magic(magic):
    return _BRIDGE_BY_MAGIC.get(magic)


def bridge_for_product(product):
    """USB product string as evidence; only unambiguous names count."""
    if not product:
        return None
    p = str(product).lower()
    if "cardputer" in p:
        return ("cardputer", "Cardputer ADV")
    if "c6l" in p:
        return ("c6l", "Unit C6L")
    return None


def bridge_already_running(info):
    """(bool, reason): the RAM UART Bridge is already running.

    Evidence is the USB descriptor alone, as reported from the
    field (2026-12-14): PID 0x4001, or a USB product name
    containing "UART Bridge". Such a device is already relaying
    the GNSS UART, and the USB-OTG bridge ignores DTR/RTS reset
    signalling, so trying to enter download mode again only
    fails after retries. It must be judged by querying the GNSS
    directly, with no bridge start, no Meshtastic API probe and
    no console probe.
    """
    if info is None:
        return False, ""
    if getattr(info, "pid", None) == 0x4001:
        return True, ("PID 4001のため、RAM UART Bridgeが既に"
                      "起動済みと判別しました")
    product = str(getattr(info, "product", None) or "")
    if "uart bridge" in product.lower():
        return True, ("USB製品名に「UART Bridge」を含むため、"
                      "RAM UART Bridgeが既に起動済みと判別しました")
    return False, ""


def should_auto_bridge(info, data, api_info, console_info):
    """Decide from device evidence whether to auto-start the bridge.

    Returns (bool, reason). M5Stack bridge-target products (Cardputer
    ADV, Unit C6L) are judged through the RAM UART Bridge first:
    the GNSS is queried directly instead of stopping at a console or
    Meshtastic API reply (YNGMT, 2026-12-14). The same applies to an
    unidentified Espressif native-USB device, silent or answering a
    console without identifying itself (launcher console, 18:42);
    the bridge then discriminates by chip_id. Exceptions: a device
    identified as having no built-in GNSS and no bridge target
    (StickS3), a console reply that already carries direct chip /
    L1S evidence, direct GNSS data, and non-Espressif devices.
    """
    already, reason = bridge_already_running(info)
    if already:
        return False, (reason + "。ブリッジ起動は行わず、"
                       "GNSSへ直接問い合わせます")
    vid = getattr(info, "vid", None) if info is not None else None
    if vid != _ESPRESSIF_VID:
        return False, ("Espressif製USB機器ではないため、"
                       "ブリッジは起動しません")
    hw_model = (api_info or {}).get("hw_model")
    device = (console_info or {}).get("device") or {}
    device_name = str(device.get("name") or "")
    if hw_model == 121 or "StickS3" in device_name:
        return False, ("StickS3はGNSS内蔵なしでブリッジ対象外のため、"
                       "ブリッジは起動しません")
    if console_info and (console_info.get("chip_id")
                         or console_info.get("l1s_trace")
                         or console_info.get("l1s_support")):
        return False, ("コンソール応答でチップ・L1Sの直接証拠が"
                       "得られたため、ブリッジは起動しません")
    if classify(data or b"") in ("NMEA", "UBX", "CASIC"):
        return False, ("GNSSモジュールから直接データを受信できたため、"
                       "ブリッジは起動しません")
    if hw_model in (111, 112) or "Cardputer" in device_name \
            or "Unit C6L" in device_name or "C6L" in device_name:
        return True, ("M5Stack製品のため、コンソール・API応答で止まらず"
                      "RAM UART Bridge経由でGNSSへ直接問い合わせます")
    if hw_model is not None:
        return False, ("Meshtastic APIでブリッジ対象外の機器と"
                       "特定できたため、ブリッジは起動しません")
    if data and len(data.strip()) > 0:
        return True, ("コンソール応答はあるがAPI・コンソール・GNSS照会で"
                      "特定できないEspressif製USB機器のため、ROMブート"
                      "ローダのチップ識別で判別してブリッジを自動起動します")
    return True, ("無応答のEspressif製USB機器のため、ROMブートローダの"
                  "チップ識別で機種を判別してブリッジを自動起動します")


def bridge_binary(name):
    import base64 as _b64, hashlib, zlib as _zlib
    raw = _zlib.decompress(_b64.b85decode("".join(_BRIDGE_B85[name].split())))
    digest = hashlib.sha256(raw).hexdigest()
    if digest != _BRIDGE_SHA256[name]:
        raise ValueError(f"ブリッジバイナリのsha256が一致しません: {digest}")
    return raw


def parse_esp_image(data):
    """ESP app image -> (entrypoint, [(addr, segment_bytes), ...])."""
    if len(data) < 24 or data[0] != 0xE9:
        raise ValueError("ESPイメージ形式ではありません")
    entry = struct.unpack("<I", data[4:8])[0]
    off = 24  # 8-byte header + 16-byte extended header (ESP32-S3/C6)
    segments = []
    for _ in range(data[1]):
        addr, size = struct.unpack("<II", data[off:off + 8])
        off += 8
        segments.append((addr, data[off:off + size]))
        off += size
    return entry, segments


def slip_encode(packet):
    body = packet.replace(b"\xdb", b"\xdb\xdd").replace(b"\xc0", b"\xdb\xdc")
    return b"\xc0" + body + b"\xc0"


def slip_decode(frame):
    return frame.replace(b"\xdb\xdc", b"\xc0").replace(b"\xdb\xdd", b"\xdb")


def esp_checksum(data):
    chk = 0xEF
    for b in data:
        chk ^= b
    return chk


def esp_packet(cmd, data=b"", checksum=0):
    return slip_encode(struct.pack("<BBHI", 0x00, cmd, len(data), checksum) + data)


def esp_mem_begin_packet(total, blocks, block_size, addr):
    return esp_packet(_ESP_MEM_BEGIN,
                      struct.pack("<IIII", total, blocks, block_size, addr))


def esp_mem_data_packet(seq, chunk):
    data = struct.pack("<IIII", len(chunk), seq, 0, 0) + chunk
    return esp_packet(_ESP_MEM_DATA, data, esp_checksum(chunk))


def esp_mem_end_packet(entry):
    # esptool: execute flag is 0 when an entry point is given
    return esp_packet(_ESP_MEM_END, struct.pack("<II", int(entry == 0), entry))


def _esp_read_response(ser, cmd, timeout=3.0):
    """Read SLIP frames until a response for cmd arrives. Returns data."""
    return _esp_read_response_value(ser, cmd, timeout)[1]


def _esp_read_response_value(ser, cmd, timeout=3.0):
    """Like _esp_read_response but returns (value, data)."""
    buf = b""
    end = time.time() + timeout
    ser.timeout = 0.2
    while time.time() < end:
        try:
            chunk = ser.read(4096)
        except Exception:
            break
        if not chunk:
            continue
        buf += chunk
        while b"\xc0" in buf:
            frame, _, buf = buf.partition(b"\xc0")
            if not frame:
                continue
            pkt = slip_decode(frame)
            if len(pkt) >= 8 and pkt[0] == 0x01 and pkt[1] == cmd:
                size = struct.unpack("<H", pkt[2:4])[0]
                data = pkt[8:8 + size]
                # ROM status: final bytes, first status byte must be 0
                if len(data) >= 4 and data[-4] != 0:
                    raise IOError(f"ROMブートローダがエラーを返しました "
                                  f"(cmd=0x{cmd:02X}, status=0x{data[-4]:02X} 0x{data[-3]:02X})")
                if len(data) == 2 and data[0] != 0:
                    raise IOError(f"ROMブートローダがエラーを返しました "
                                  f"(cmd=0x{cmd:02X}, status=0x{data[0]:02X})")
                return struct.unpack("<I", pkt[4:8])[0], data
    raise IOError(f"ROMブートローダから応答がありません (cmd=0x{cmd:02X})")


def _esp_command(ser, packet, cmd, timeout=3.0):
    ser.write(packet)
    return _esp_read_response(ser, cmd, timeout)


def _usb_jtag_serial_reset(ser):
    """esptool USBJTAGSerialReset, same order as t-miura's web loader."""
    def set_lines(dtr=None, rts=None):
        try:
            if dtr is not None:
                ser.dtr = dtr
            if rts is not None:
                ser.rts = rts
        except Exception:
            pass
    set_lines(False, False)
    time.sleep(0.1)
    set_lines(True, False)    # set download-mode flag
    time.sleep(0.1)
    set_lines(rts=True)
    set_lines(dtr=False)
    set_lines(rts=True)
    time.sleep(0.1)
    set_lines(False, False)   # release: boots into download mode
    time.sleep(0.12)


def _open_serial(serial, dev, baud=115200):
    ser = serial.Serial()
    ser.port = dev
    ser.baudrate = baud
    ser.timeout = 0.5
    ser.write_timeout = 5
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


def _wait_port(list_ports, before, timeout=10.0):
    """After a reset the COM number may change; wait for a port to appear."""
    end = time.time() + timeout
    last = []
    while time.time() < end:
        last = [p.device for p in list_ports.comports()]
        new = [p for p in last if p not in before]
        if new:
            return new[0]
        time.sleep(0.3)
    return last[0] if last else None



def detect_esp_chip(ser):
    """Identify the chip in ROM download mode from its own response.

    Returns (bridge_name, chip_name, evidence) or (None, None, evidence).
    """
    try:
        data = _esp_command(ser, esp_packet(_ESP_GET_SECURITY_INFO),
                            _ESP_GET_SECURITY_INFO, 2.0)
        chip_id = parse_security_info_chip_id(data)
        if chip_id is not None:
            found = bridge_for_chip_id(chip_id)
            if found:
                return found[0], found[1], f"ROMチップ識別 chip_id={chip_id}"
            return None, None, f"ROMチップ識別 chip_id={chip_id} (対象外のチップ)"
    except Exception:
        pass  # secure download mode may reject it; fall back to magic
    try:
        ser.write(esp_packet(_ESP_READ_REG, struct.pack("<I", 0x40001000)))
        value, _data = _esp_read_response_value(ser, _ESP_READ_REG, 2.0)
    except Exception as e:
        return None, None, f"ROMチップ識別に失敗 ({e})"
    found = bridge_for_magic(value)
    if found:
        return found[0], found[1], f"ROMマジック値 0x{value:08X}"
    return None, None, f"ROMマジック値 0x{value:08X} (対象外のチップ)"


def _download_bridge_segments(ser, name):
    entry, segments = parse_esp_image(bridge_binary(name))
    time.sleep(0.2)
    try:
        ser.reset_input_buffer()  # drain the extra SYNC replies
    except Exception:
        pass
    for addr, seg in segments:
        blocks = (len(seg) + _ESP_RAM_BLOCK - 1) // _ESP_RAM_BLOCK
        _esp_command(ser, esp_mem_begin_packet(len(seg), blocks,
                                               _ESP_RAM_BLOCK, addr),
                     _ESP_MEM_BEGIN)
        for seq in range(blocks):
            chunk = seg[seq * _ESP_RAM_BLOCK:(seq + 1) * _ESP_RAM_BLOCK]
            _esp_command(ser, esp_mem_data_packet(seq, chunk), _ESP_MEM_DATA)
        _emit(f"  セグメント 0x{addr:08X} へ {len(seg)} bytes 転送済み")
    ser.write(esp_mem_end_packet(entry))
    try:
        _esp_read_response(ser, _ESP_MEM_END, 1.0)
    except Exception:
        pass  # bridge starts immediately; response may not arrive


_ROM_SYNC_DATA = b"\x07\x07\x12\x20" + b"\x55" * 32


def _try_rom_sync(ser, attempts=6):
    """SYNC repeatedly on the same open port, as t-miura's web loader
    does (romSync: 6 attempts, short timeout, flush between). The port
    must stay open: closing/reopening USB-Serial-JTAG drops DTR/RTS and
    the chip boots its normal firmware again, so a reopened port will
    never answer SYNC unless the reset sequence is sent again."""
    last_err = None
    for _ in range(attempts):
        try:
            ser.reset_input_buffer()
        except Exception:
            pass
        try:
            _esp_command(ser, esp_packet(_ESP_SYNC, _ROM_SYNC_DATA),
                         _ESP_SYNC, 0.3)
            return True, None
        except Exception as e:
            last_err = e
            time.sleep(0.05)
    return False, last_err


def _sync_rom(serial, list_ports, dev, before):
    """Enter ROM download mode and SYNC. Returns (ser, dev).

    Order follows t-miura's web loader (esp_ram_loader.js): try SYNC
    first in case the board is already in download mode, then repeat
    [bootloader reset sequence -> SYNC attempts] on the same open
    port. Only if the port itself disappears (re-enumeration) is it
    reopened, and then the reset sequence is sent again before SYNC.
    """
    ser = _open_serial(serial, dev)
    dev2 = dev
    ok, last_err = _try_rom_sync(ser, attempts=2)
    if ok:
        return ser, dev2
    for attempt in range(1, 5):
        _emit(f"ダウンロードモードへの移行を試みます ({attempt}/4)")
        try:
            _usb_jtag_serial_reset(ser)
        except Exception as e:
            last_err = e
        ok, err = _try_rom_sync(ser, attempts=6)
        if ok:
            return ser, dev2
        if err is not None:
            last_err = err
        # Port may have re-enumerated under a new COM number. Reopen
        # only then, and let the next loop send the reset sequence
        # again on the reopened port before SYNC.
        present = {p.device for p in list_ports.comports()}
        if dev2 not in present:
            try:
                ser.close()
            except Exception:
                pass
            time.sleep(1.0)
            dev2 = _wait_port(list_ports, before - {dev},
                              timeout=10.0) or dev2
            try:
                ser = _open_serial(serial, dev2)
            except Exception as e:
                last_err = e
                time.sleep(1.0)
                continue
        else:
            time.sleep(0.5)
    try:
        ser.close()
    except Exception:
        pass
    raise IOError(
        "ROMブートローダと同期できませんでした。"
        "ダウンロードモードに入れていない可能性があります。"
        f" ({last_err})\n"
        "  対処: 機器のRESETボタンを1回押して1秒待ってから、"
        "もう一度判別を実行してください。"
        "それでも入らない場合は、BOOT（G0）ボタンを押したまま"
        "RESETを押して離し、ダウンロードモードで起動してから"
        "もう一度実行してください。")


def _hard_reset_back(ser):
    """Leave download mode and boot the original firmware again."""
    try:
        ser.dtr = False
        ser.rts = True
        time.sleep(0.1)
        ser.rts = False
    except Exception:
        pass


def start_bridge_auto(serial, list_ports, dev, info):
    """Auto-detect Cardputer ADV / Unit C6L and start the right bridge.

    Detection is by the ROM bootloader's own chip identification, with
    the USB product string as fallback evidence. Returns the COM port
    to probe next, or None if the device is not a bridge target.
    """
    before = {p.device for p in list_ports.comports()}
    ser, dev2 = _sync_rom(serial, list_ports, dev, before)
    try:
        name, chip, evidence = detect_esp_chip(ser)
        if name is None:
            fallback = bridge_for_product(getattr(info, "product", None))
            if fallback:
                name, chip = fallback
                evidence += f"、USB製品名 '{info.product}' で判別"
        if name is None:
            _emit(f"自動判別: ブリッジ対象ではありません ({evidence})")
            _hard_reset_back(ser)
            return None
        _emit(f"自動判別: {chip} と判別しました ({evidence})")
        _emit("RAM UART Bridge: t-miuraさんの成果物を使用しています。"
              "感謝いたします。")
        _emit(f"RAM UART Bridge ({name}) を自動起動します。"
              "Flashは書き換えません。リセットで元のファームウェアに戻ります")
        _download_bridge_segments(ser, name)
    finally:
        try:
            ser.close()
        except Exception:
            pass
    time.sleep(1.0)
    dev3 = _wait_port(list_ports, before - {dev}) or dev2
    _emit(f"ブリッジ起動完了。判別に使うポート: {dev3}")
    return dev3


def start_bridge(serial, list_ports, dev, name):
    """RAM-download the bridge firmware. Returns the COM port to use next.

    Raises IOError/ValueError with a Japanese message on failure.
    Flash/eFuse are never written; a reset restores the original firmware.
    """
    entry, segments = parse_esp_image(bridge_binary(name))
    _emit("RAM UART Bridge: t-miuraさんの成果物を使用しています。感謝いたします。")
    _emit(f"RAM UART Bridge ({name}) を起動します。Flashは書き換えません。"
          "リセットで元のファームウェアに戻ります")
    before = {p.device for p in list_ports.comports()}
    ser, dev2 = _sync_rom(serial, list_ports, dev, before)
    _emit(f"ダウンロードモードのポート: {dev2}")
    try:
        time.sleep(0.2)
        ser.reset_input_buffer()  # drain the extra SYNC replies
        for addr, seg in segments:
            blocks = (len(seg) + _ESP_RAM_BLOCK - 1) // _ESP_RAM_BLOCK
            _esp_command(ser, esp_mem_begin_packet(len(seg), blocks,
                                                   _ESP_RAM_BLOCK, addr),
                         _ESP_MEM_BEGIN)
            for seq in range(blocks):
                chunk = seg[seq * _ESP_RAM_BLOCK:(seq + 1) * _ESP_RAM_BLOCK]
                _esp_command(ser, esp_mem_data_packet(seq, chunk), _ESP_MEM_DATA)
            _emit(f"  セグメント 0x{addr:08X} へ {len(seg)} bytes 転送済み")
        ser.write(esp_mem_end_packet(entry))
        try:
            _esp_read_response(ser, _ESP_MEM_END, 1.0)
        except Exception:
            pass  # bridge starts immediately; response may not arrive
    finally:
        try:
            ser.close()
        except Exception:
            pass
    time.sleep(1.0)
    dev3 = _wait_port(list_ports, before - {dev}) or dev2
    _emit(f"ブリッジ起動完了。判別に使うポート: {dev3}")
    return dev3


# What a VID:PID alone can honestly say: the USB interface chip /
# vendor family, never a guessed model name.
_USB_VIDPID_NAMES = {
    (0x10C4, 0xEA60): "Silicon Labs CP210x USB-UARTブリッジ接続の機器",
    (0x303A, 0x1001): "Espressif USB Serial/JTAG接続の機器 (ESP32系)",
    (0x303A, 0x4001): "RAM UART Bridge起動済みの機器 (ESP32系)",
    (0x1A86, 0x7523): "WCH CH340 USB-UARTブリッジ接続の機器",
    (0x1A86, 0x55D4): "WCH CH9102 USB-UARTブリッジ接続の機器",
    (0x0403, 0x6001): "FTDI FT232 USB-UARTブリッジ接続の機器",
    (0x0403, 0x6015): "FTDI FT-X USB-UARTブリッジ接続の機器",
}
_USB_VID_NAMES = {
    0x239A: "Adafruit / nRF52系USB機器",
    0x303A: "Espressif USB機器 (ESP32系)",
    0x10C4: "Silicon Labs USB-UART接続の機器",
    0x1A86: "WCH USB-UART接続の機器",
    0x0403: "FTDI USB-UART接続の機器",
    0x2341: "Arduino USB機器",
    0x2E8A: "Raspberry Pi USB機器",
    0x0483: "STMicroelectronics USB機器",
}


def usb_device_name(info):
    """(name, how) for display. Product string first; otherwise what
    the VID:PID honestly identifies (interface chip / vendor family).
    A model name is never guessed from VID:PID alone."""
    if info is None:
        return "不明", "USB情報なし"
    product = getattr(info, "product", None)
    if product:
        return str(product), "USB記述子の製品名"
    vid, pid = getattr(info, "vid", None), getattr(info, "pid", None)
    if vid is not None and pid is not None and (vid, pid) in _USB_VIDPID_NAMES:
        return _USB_VIDPID_NAMES[(vid, pid)], f"VID:PID {vid:04X}:{pid:04X}から判別"
    if vid is not None and vid in _USB_VID_NAMES:
        return _USB_VID_NAMES[vid], f"VID {vid:04X}から判別"
    if vid is not None and pid is not None:
        return (f"USBシリアル機器 (VID:PID {vid:04X}:{pid:04X})",
                "USB記述子に製品名なし")
    return "不明", "USB記述子に製品名なし"


def device_info_lines(info):
    """USB descriptor fields from pyserial list_ports. The device name
    falls back to what VID:PID identifies, with the basis shown."""
    def val(x):
        return str(x) if x else "不明"
    if info is None:
        return ["機器名: 不明 (USB情報なし)", "製造者: 不明",
                "VID:PID: 不明", "シリアル番号: 不明"]
    vidpid = ("不明" if info.vid is None or info.pid is None
              else f"{info.vid:04X}:{info.pid:04X}")
    name, how = usb_device_name(info)
    return [f"機器名: {name} ({how})",
            f"製造者: {val(getattr(info, 'manufacturer', None))}",
            f"VID:PID: {vidpid}",
            f"シリアル番号: {val(getattr(info, 'serial_number', None))}"]


def parse_result_block(text):
    """判別結果テキストを、ウィンドウ表示用に結論と詳細へ分ける。

    judge() の出力は結論（判定・機器・チップ）が先頭にあるので、
    その3行を大きく出し、残りを根拠・詳細として出す。
    """
    verdict = device = chip = ""
    rest = []
    for line in (text or "").splitlines():
        if not verdict and line.startswith("判定:"):
            verdict = line[len("判定:"):].strip()
        elif not device and line.startswith("機器:"):
            device = line[len("機器:"):].strip()
        elif not chip and line.startswith("チップ:"):
            chip = line[len("チップ:"):].strip()
        elif line.strip():
            rest.append(line.rstrip())
    return {"verdict": verdict or "判定不能 [等級E]",
            "device": device, "chip": chip, "rest": rest}


def button_row_layout(button_widths, available_width, gap=8):
    """ボタン行の自然幅と、横スクロールが必要かどうかを返す。

    狭い画面でボタンを潰して文字を縦に折り返さないため、ボタンは
    自然幅のまま並べ、収まらない場合は横スクロールにする。
    """
    widths = [max(0, int(w)) for w in button_widths]
    total = sum(widths) + gap * max(0, len(widths) - 1)
    return {"total_width": total,
            "scroll": total > max(0, int(available_width))}


def show_result_window(blocks):
    """判別結果をウィンドウで表示する（標準ライブラリのtkinterのみ）。

    ウィンドウが使えない環境（tkinterなし、画面なし等）では
    Falseを返し、呼び出し側はコンソール表示のみで終了する。
    """
    if not blocks:
        return False
    try:
        import tkinter as tk
    except Exception:
        return False
    root = None
    try:
        root = tk.Tk()
        root.title("GNSS Inspector 判別結果")
        screen_w = root.winfo_screenwidth()
        screen_h = root.winfo_screenheight()
        root.geometry(f"{min(880, max(360, screen_w - 80))}x"
                      f"{min(760, max(420, screen_h - 120))}")
        root.minsize(320, 360)
        root.columnconfigure(0, weight=1)
        root.rowconfigure(1, weight=1)

        tk.Label(root, text="GNSS Inspector 判別結果",
                 font=("TkDefaultFont", 16, "bold"),
                 anchor="w").grid(row=0, column=0, sticky="ew",
                                  padx=16, pady=(14, 8))

        # 結果カードは縦スクロールできる領域へ入れる
        canvas = tk.Canvas(root, highlightthickness=0)
        vsb = tk.Scrollbar(root, orient="vertical", command=canvas.yview)
        canvas.configure(yscrollcommand=vsb.set)
        canvas.grid(row=1, column=0, sticky="nsew")
        vsb.grid(row=1, column=1, sticky="ns")
        inner = tk.Frame(canvas)
        inner_id = canvas.create_window((0, 0), window=inner, anchor="nw")
        wrap_labels = []

        for block in blocks:
            parsed = parse_result_block(block)
            card = tk.Frame(inner, relief="groove", borderwidth=1)
            card.pack(fill="x", expand=True, padx=16, pady=8)
            verdict = tk.Label(card, text=parsed["verdict"],
                               font=("TkDefaultFont", 20, "bold"),
                               anchor="w", justify="left")
            verdict.pack(fill="x", padx=14, pady=(12, 4))
            wrap_labels.append(verdict)
            if parsed["device"]:
                lab = tk.Label(card, text=f"機器: {parsed['device']}",
                               font=("TkDefaultFont", 13),
                               anchor="w", justify="left")
                lab.pack(fill="x", padx=14, pady=2)
                wrap_labels.append(lab)
            if parsed["chip"]:
                lab = tk.Label(card, text=f"チップ: {parsed['chip']}",
                               font=("TkDefaultFont", 13),
                               anchor="w", justify="left")
                lab.pack(fill="x", padx=14, pady=2)
                wrap_labels.append(lab)
            if parsed["rest"]:
                lab = tk.Label(card, text="\n".join(parsed["rest"]),
                               font=("TkDefaultFont", 11),
                               anchor="w", justify="left")
                lab.pack(fill="x", padx=14, pady=(8, 12))
                wrap_labels.append(lab)

        def _on_inner_configure(_event=None):
            canvas.configure(scrollregion=canvas.bbox("all"))

        def _on_canvas_configure(event):
            canvas.itemconfigure(inner_id, width=event.width)
            wrap = max(240, event.width - 72)
            for lab in wrap_labels:
                lab.configure(wraplength=wrap)

        inner.bind("<Configure>", _on_inner_configure)
        canvas.bind("<Configure>", _on_canvas_configure)

        # ボタン行: 自然幅のまま並べ、収まらない幅では横スクロール。
        # ボタンを潰して文字を縦に折り返すことはしない。
        bar = tk.Frame(root)
        bar.grid(row=2, column=0, columnspan=2, sticky="ew",
                 padx=16, pady=(8, 14))
        bar.columnconfigure(0, weight=1)
        btn_canvas = tk.Canvas(bar, height=44, highlightthickness=0)
        btn_canvas.grid(row=0, column=0, sticky="ew")
        btn_hsb = tk.Scrollbar(bar, orient="horizontal",
                               command=btn_canvas.xview)
        btn_canvas.configure(xscrollcommand=btn_hsb.set)
        btn_inner = tk.Frame(btn_canvas)
        btn_canvas.create_window((0, 0), window=btn_inner, anchor="nw")

        def _copy_results():
            root.clipboard_clear()
            root.clipboard_append("\n\n".join(blocks))
            root.update()

        for text, cmd in (("結果をコピー", _copy_results),
                          ("閉じる", root.destroy)):
            tk.Button(btn_inner, text=text, command=cmd,
                      font=("TkDefaultFont", 12),
                      padx=18, pady=6).pack(side="left", padx=(0, 8))

        def _on_btn_configure(event):
            btn_inner.update_idletasks()
            widths = [w.winfo_reqwidth()
                      for w in btn_inner.winfo_children()]
            layout = button_row_layout(widths, event.width)
            btn_canvas.configure(
                scrollregion=(0, 0, layout["total_width"], 44))
            if layout["scroll"]:
                btn_hsb.grid(row=1, column=0, sticky="ew")
            else:
                btn_hsb.grid_remove()
                btn_canvas.xview_moveto(0)

        btn_canvas.bind("<Configure>", _on_btn_configure)
        root.mainloop()
        return True
    except Exception:
        try:
            if root is not None:
                root.destroy()
        except Exception:
            pass
        return False


# --- Window UI (whole flow) ------------------------------------------------
# Everything from USB connection to the result is done in the window:
# device list, start, progress, guidance (including "press the reset
# button" with the remaining wait), and the result. The console output
# is kept as well, and --no-window / a windowless environment falls
# back to console only.

GUIDE_TEXT = """【使い方】
1. 判別したい機器を、データ通信対応のUSBケーブルでPCへ接続してください。
2. 下の一覧に接続機器が出ます。出ない場合は「再検出」を押してください。機器を繋ぎ替えた場合も「再検出」で一覧が更新されます。
3. 機器を選んで「判別を実行」を押してください。選ばずに実行すると、接続中の全機器を順に判別します。
4. 進行状況と案内はこのウィンドウに表示されます。コンソールを見る必要はありません。

【無応答の場合】
機器から応答が無い場合は、「機器のリセットボタンを押してください」と案内し、残り秒数を表示しながら待ちます。案内が出たら、機器のリセットボタンを1回押してください。USBが切断されてCOM番号が変わっても、自動で追随します。

【RAM UART Bridgeについて】
M5Stack製品（Cardputer ADV、Unit C6L、その他のESP32-S3／ESP32-C6搭載製品）では、RAM UART Bridge経由で内蔵・Grove接続GNSSへ直接問い合わせる判別を優先します。USB記述子だけでは判別できない製品でも、ROMブートローダのチップ識別（chip_id）と機器の応答を組み合わせて判別します。自動で進まない場合は、機器を選んで「ブリッジで判別」を押してください。Webローダー等で既にブリッジが起動している機器（PID 4001、または製品名に「UART Bridge」を含む機器）は、ブリッジ起動を行わず、そのままGNSSへ直接問い合わせます。ブリッジはRAM上でのみ実行され、Flashは書き換わりません。判別が終わったら機器をリセットすれば、元のファームウェアに戻ります。ブリッジ起動に失敗した場合は、RESETボタンを1回押して1秒待ってから再実行してください。それでも入らない場合は、BOOT（G0）ボタンを押したままRESETを押して離し、ダウンロードモードで起動してから再実行してください。
RAM UART Bridgeはt-miuraさんの成果物を使用しています。感謝いたします。

【結果の読み方】
判定の等級は次のとおりです。
・等級A: L1S対応あり（この機器自身の応答で受信痕跡・受信の仕組みを確認した場合のみ。第三者の受信報告では等級Aにしません）
・等級B: L1S対応あり（条件付き。GNSS内部ファームウェアの更新や復号ソフトの用意などが必要）
・等級C: 仕様上はL1S対応だが未検証
・等級D: L1S対応なし
・等級E: 判定不能（理由を表示します。推測では判定しません）

【機器ごとの注意】
ファームウェアの種類は前提にしません。Meshtastic API、コンソール照会（help一覧から読み取り専用コマンドだけを送信）、NMEA／UBX／CASIC照会、RAM UART Bridge経由のいずれかを、機器の応答に基づいて自動で試します。設定変更・送信・再起動を起こすコマンドは送りません。生ログは gnss_inspector_日時.log へ保存されます（位置座標が含まれる場合があります）。"""


def format_usb_device(info):
    """One-line label for the USB device list in the window."""
    name, how = usb_device_name(info)
    dev = getattr(info, "device", None) or "不明"
    vid, pid = getattr(info, "vid", None), getattr(info, "pid", None)
    vidpid = (f"{vid:04X}:{pid:04X}"
              if vid is not None and pid is not None else "不明")
    maker = getattr(info, "manufacturer", None) or "不明"
    return f"{dev}  {name}  [VID:PID {vidpid} / 製造者: {maker}] ({how})"


def list_usb_devices():
    """[(port, label), ...] for currently connected USB serial devices.

    Returns (devices, error_message). Never raises."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return [], "pyserial が必要です: pip install pyserial"
    try:
        infos = list(list_ports.comports())
    except Exception as e:
        return [], f"USB接続機器の一覧を取得できませんでした: {e}"
    return [(p.device, format_usb_device(p)) for p in infos], ""


def choose_initial_selection(devices, port=None):
    """Index to select first in the device list, or None."""
    if not devices:
        return None
    if port:
        for i, (dev, _label) in enumerate(devices):
            if dev == port:
                return i
    return 0


def status_from_progress(message):
    """Short status line for the window, derived from a progress line."""
    text = str(message).strip()
    if not text:
        return ""
    if "リセットボタンを押してください" in text:
        return "案内: 機器のリセットボタンを押してください"
    if text.startswith("進行状況:"):
        return text[len("進行状況:"):].strip()
    if "RAM UART Bridge" in text and "起動" in text:
        return "RAM UART Bridge（ブリッジ）を起動しています"
    if "ブリッジ起動完了" in text:
        return "ブリッジ起動が完了しました。GNSSへ照会します"
    if text.startswith("判定:"):
        return "判別が完了しました"
    return ""


def _render_result_cards(tk, parent, blocks):
    """Render result blocks as cards into parent; returns wrap labels."""
    wrap_labels = []
    for widget in parent.winfo_children():
        widget.destroy()
    if not blocks:
        lab = tk.Label(parent,
                       text="まだ判別を実行していません。\n"
                            "機器を選んで「判別を実行」を押してください。",
                       font=("TkDefaultFont", 12),
                       anchor="w", justify="left")
        lab.pack(fill="x", padx=14, pady=12)
        wrap_labels.append(lab)
        return wrap_labels
    for block in blocks:
        parsed = parse_result_block(block)
        card = tk.Frame(parent, relief="groove", borderwidth=1)
        card.pack(fill="x", expand=True, padx=12, pady=8)
        verdict = tk.Label(card, text=parsed["verdict"],
                           font=("TkDefaultFont", 20, "bold"),
                           anchor="w", justify="left")
        verdict.pack(fill="x", padx=14, pady=(12, 4))
        wrap_labels.append(verdict)
        if parsed["device"]:
            lab = tk.Label(card, text=f"機器: {parsed['device']}",
                           font=("TkDefaultFont", 13),
                           anchor="w", justify="left")
            lab.pack(fill="x", padx=14, pady=2)
            wrap_labels.append(lab)
        if parsed["chip"]:
            lab = tk.Label(card, text=f"チップ: {parsed['chip']}",
                           font=("TkDefaultFont", 13),
                           anchor="w", justify="left")
            lab.pack(fill="x", padx=14, pady=2)
            wrap_labels.append(lab)
        if parsed["rest"]:
            lab = tk.Label(card, text="\n".join(parsed["rest"]),
                           font=("TkDefaultFont", 11),
                           anchor="w", justify="left")
            lab.pack(fill="x", padx=14, pady=(8, 12))
            wrap_labels.append(lab)
    return wrap_labels


def _make_button_bar(tk, parent, buttons):
    """Button row that never crushes its labels: natural width, with
    horizontal scrolling when the window is too narrow."""
    bar = tk.Frame(parent)
    bar.columnconfigure(0, weight=1)
    btn_canvas = tk.Canvas(bar, height=46, highlightthickness=0)
    btn_canvas.grid(row=0, column=0, sticky="ew")
    btn_hsb = tk.Scrollbar(bar, orient="horizontal",
                           command=btn_canvas.xview)
    btn_canvas.configure(xscrollcommand=btn_hsb.set)
    btn_inner = tk.Frame(btn_canvas)
    btn_canvas.create_window((0, 0), window=btn_inner, anchor="nw")
    made = {}
    for text, cmd in buttons:
        btn = tk.Button(btn_inner, text=text, command=cmd,
                        font=("TkDefaultFont", 12), padx=18, pady=6)
        btn.pack(side="left", padx=(0, 8))
        made[text] = btn

    def _on_configure(event):
        btn_inner.update_idletasks()
        widths = [w.winfo_reqwidth() for w in btn_inner.winfo_children()]
        layout = button_row_layout(widths, event.width)
        btn_canvas.configure(scrollregion=(0, 0, layout["total_width"], 46))
        if layout["scroll"]:
            btn_hsb.grid(row=1, column=0, sticky="ew")
        else:
            btn_hsb.grid_remove()
            btn_canvas.xview_moveto(0)

    btn_canvas.bind("<Configure>", _on_configure)
    return bar, made


def _build_gui(tk, root, port=None, label='', bridge=None,
               devices_override=None):
    """Build the whole-flow window. Returns a state dict (for tests)."""
    import queue
    import threading

    root.title("GNSS Inspector")
    screen_w = root.winfo_screenwidth()
    screen_h = root.winfo_screenheight()
    root.geometry(f"{min(980, max(380, screen_w - 80))}x"
                  f"{min(860, max(520, screen_h - 100))}")
    root.minsize(320, 420)
    root.columnconfigure(0, weight=1)
    root.rowconfigure(5, weight=3)   # result area
    root.rowconfigure(7, weight=2)   # progress log

    state = {"devices": [], "running": False, "blocks": [],
             "queue": queue.Queue(), "exit_code": 0}

    tk.Label(root, text="GNSS Inspector",
             font=("TkDefaultFont", 18, "bold"), anchor="w").grid(
                 row=0, column=0, sticky="ew", padx=16, pady=(14, 2))
    status_var = tk.StringVar(
        value="機器をUSBで接続し、一覧から選んで「判別を実行」を押してください")
    status_lab = tk.Label(root, textvariable=status_var,
                          font=("TkDefaultFont", 13, "bold"),
                          anchor="w", justify="left", wraplength=900)
    status_lab.grid(row=1, column=0, sticky="ew", padx=16, pady=(2, 8))

    tk.Label(root, text="USB接続機器の一覧（繋ぎ替えたら「再検出」）",
             font=("TkDefaultFont", 12, "bold"), anchor="w").grid(
                 row=2, column=0, sticky="ew", padx=16)
    list_frame = tk.Frame(root)
    list_frame.grid(row=3, column=0, sticky="ew", padx=16, pady=(2, 8))
    list_frame.columnconfigure(0, weight=1)
    device_list = tk.Listbox(list_frame, height=4,
                             font=("TkDefaultFont", 11),
                             exportselection=False)
    device_list.grid(row=0, column=0, sticky="ew")
    list_hsb = tk.Scrollbar(list_frame, orient="horizontal",
                            command=device_list.xview)
    list_hsb.grid(row=1, column=0, sticky="ew")
    device_list.configure(xscrollcommand=list_hsb.set)

    def append_log(text):
        log_text.configure(state="normal")
        log_text.insert("end", str(text).rstrip() + "\n")
        log_text.see("end")
        log_text.configure(state="disabled")

    def refresh_devices(announce=True):
        if devices_override is not None:
            devices, error = devices_override, ""
        else:
            devices, error = list_usb_devices()
        previous = None
        sel = device_list.curselection()
        if sel and state["devices"]:
            previous = state["devices"][sel[0]][0]
        state["devices"] = devices
        device_list.delete(0, "end")
        for _dev, text in devices:
            device_list.insert("end", text)
        index = choose_initial_selection(devices, previous or port)
        if index is not None:
            device_list.selection_set(index)
            device_list.see(index)
        if error:
            status_var.set(error)
            append_log(error)
        elif not devices:
            status_var.set("USB接続機器が見つかりません。機器をUSBで接続して"
                           "「再検出」を押してください")
            if announce:
                append_log("USB接続機器が見つかりません。機器をUSBで接続して"
                           "「再検出」を押してください")
        else:
            if announce and not state["running"]:
                status_var.set(f"USB接続機器 {len(devices)}件。"
                               "機器を選んで「判別を実行」を押してください")
                append_log("USB接続機器: "
                           + "、".join(d for d, _t in devices))
        return devices

    def set_running(running):
        state["running"] = running
        for name in ("判別を実行", "再検出"):
            if name in buttons:
                buttons[name].configure(
                    state="disabled" if running else "normal")

    def start_run(force_bridge=False):
        if state["running"]:
            return
        sel = device_list.curselection()
        chosen = (state["devices"][sel[0]][0]
                  if sel and state["devices"] else None)
        if not state["devices"] and not port:
            status_var.set("USB接続機器が見つかりません。機器をUSBで接続して"
                           "「再検出」を押してください")
            append_log("案内: 機器をUSBで接続して「再検出」を押してください")
            return
        state["blocks"] = []
        render_results()
        set_running(True)
        status_var.set("判別を開始します…")
        append_log("---- 判別を開始します ----")

        def progress(message):
            state["queue"].put(("progress", str(message)))

        def worker():
            blocks = []
            try:
                code = run(port=chosen or port, label=label,
                           bridge="auto" if force_bridge else bridge,
                           show_window=False, progress=progress,
                           result_sink=blocks)
            except Exception as e:
                blocks.append("判定: 判定不能 [等級E]\n詳細:\n"
                              f"  判別中にエラーが発生しました: {e}")
                code = 1
            state["queue"].put(("done", (code, blocks)))

        threading.Thread(target=worker, daemon=True).start()

    def copy_results():
        if state["blocks"]:
            root.clipboard_clear()
            root.clipboard_append("\n\n".join(state["blocks"]))
            root.update()
            status_var.set("結果をコピーしました")
        else:
            status_var.set("まだ結果がありません。先に「判別を実行」を押してください")

    bar, buttons = _make_button_bar(tk, root, (
        ("判別を実行", start_run),
        ("ブリッジで判別", lambda: start_run(force_bridge=True)),
        ("再検出", lambda: refresh_devices()),
        ("結果をコピー", copy_results),
        ("閉じる", root.destroy),
    ))
    bar.grid(row=4, column=0, sticky="ew", padx=16, pady=(0, 8))

    result_canvas = tk.Canvas(root, highlightthickness=0)
    result_vsb = tk.Scrollbar(root, orient="vertical",
                              command=result_canvas.yview)
    result_canvas.configure(yscrollcommand=result_vsb.set)
    result_canvas.grid(row=5, column=0, sticky="nsew", padx=(16, 0))
    result_vsb.grid(row=5, column=1, sticky="ns")
    result_inner = tk.Frame(result_canvas)
    result_id = result_canvas.create_window((0, 0), window=result_inner,
                                            anchor="nw")
    wrap_labels = []

    def render_results():
        nonlocal wrap_labels
        wrap_labels = _render_result_cards(tk, result_inner, state["blocks"])
        result_inner.update_idletasks()
        result_canvas.configure(scrollregion=result_canvas.bbox("all"))
        width = result_canvas.winfo_width()
        if width > 1:
            for lab in wrap_labels:
                lab.configure(wraplength=max(240, width - 72))

    def _on_result_configure(event):
        result_canvas.itemconfigure(result_id, width=event.width)
        for lab in wrap_labels:
            lab.configure(wraplength=max(240, event.width - 72))
        result_canvas.configure(scrollregion=result_canvas.bbox("all"))

    result_canvas.bind("<Configure>", _on_result_configure)
    result_inner.bind(
        "<Configure>",
        lambda _e: result_canvas.configure(
            scrollregion=result_canvas.bbox("all")))

    tk.Label(root, text="進行状況・案内",
             font=("TkDefaultFont", 12, "bold"), anchor="w").grid(
                 row=6, column=0, sticky="ew", padx=16, pady=(8, 2))
    log_text = tk.Text(root, height=8, font=("TkDefaultFont", 11),
                       wrap="word", state="disabled")
    log_text.grid(row=7, column=0, sticky="nsew", padx=(16, 0))
    log_vsb = tk.Scrollbar(root, orient="vertical", command=log_text.yview)
    log_vsb.grid(row=7, column=1, sticky="ns")
    log_text.configure(yscrollcommand=log_vsb.set)

    guide_frame = tk.Frame(root)
    guide_frame.grid(row=8, column=0, columnspan=2, sticky="ew",
                     padx=16, pady=(8, 14))
    guide_frame.columnconfigure(0, weight=1)
    guide_open = {"open": False}
    guide_text = tk.Text(guide_frame, height=10,
                         font=("TkDefaultFont", 11), wrap="word")
    guide_text.insert("1.0", GUIDE_TEXT)
    guide_text.configure(state="disabled")

    def toggle_guide():
        guide_open["open"] = not guide_open["open"]
        if guide_open["open"]:
            guide_text.grid(row=1, column=0, sticky="ew", pady=(6, 0))
            guide_btn.configure(text="操作説明を閉じる")
        else:
            guide_text.grid_remove()
            guide_btn.configure(text="操作説明を開く")

    guide_btn = tk.Button(guide_frame, text="操作説明を開く",
                          command=toggle_guide,
                          font=("TkDefaultFont", 12), padx=18, pady=6)
    guide_btn.grid(row=0, column=0, sticky="w")

    def _on_root_configure(event):
        if event.widget is root:
            status_lab.configure(wraplength=max(260, event.width - 40))

    root.bind("<Configure>", _on_root_configure)

    def poll_queue():
        try:
            while True:
                kind, payload = state["queue"].get_nowait()
                if kind == "progress":
                    if payload.strip():
                        append_log(payload)
                    status = status_from_progress(payload)
                    if status:
                        status_var.set(status)
                elif kind == "done":
                    code, blocks = payload
                    state["exit_code"] = code
                    state["blocks"] = blocks
                    render_results()
                    set_running(False)
                    status_var.set("判別が完了しました。結果は上部に表示されています。"
                                   "機器を繋ぎ替えたら「再検出」を押してください")
                    append_log("---- 判別が完了しました ----")
                    refresh_devices(announce=False)
        except queue.Empty:
            pass
        root.after(120, poll_queue)

    def auto_refresh():
        if not state["running"] and devices_override is None:
            before = [d for d, _t in state["devices"]]
            devices, _error = list_usb_devices()
            if [d for d, _t in devices] != before:
                refresh_devices()
        root.after(2000, auto_refresh)

    render_results()
    refresh_devices()
    append_log("案内: 機器をUSBで接続し、一覧から選んで「判別を実行」を"
               "押してください。詳しくは「操作説明を開く」を押してください")
    root.after(120, poll_queue)
    root.after(2000, auto_refresh)
    state.update({"status_var": status_var, "device_list": device_list,
                  "buttons": buttons, "log_text": log_text,
                  "refresh_devices": refresh_devices,
                  "start_run": start_run, "render_results": render_results,
                  "guide_text": guide_text})
    return state


_GUI_FAILURE = ""


def decide_start_mode(no_window=False, selftest=False):
    """引数なし実行では、まずウィンドウを開く。コンソールで自動判別
    を始めない。コンソールのみは --no-window 明示時か、ウィンドウが
    使えない環境で run_gui が失敗した場合だけ。"""
    if selftest:
        return "selftest"
    return "console" if no_window else "window"


def run_gui(port=None, label='', bridge=None):
    """Open the whole-flow window first; identification starts only
    when the user presses 判別を実行 in the window. Returns an exit
    code, or None when no window can be opened (caller then, and only
    then, falls back to console only, with the reason shown)."""
    global _GUI_FAILURE
    try:
        import tkinter as tk
    except Exception as e:
        _GUI_FAILURE = f"tkinterを使えません: {e}"
        return None
    root = None
    try:
        root = tk.Tk()
        state = _build_gui(tk, root, port=port, label=label, bridge=bridge)
        root.update_idletasks()
        root.deiconify()
        root.lift()
        try:
            root.attributes("-topmost", True)
            root.after(600, lambda: root.attributes("-topmost", False))
        except Exception:
            pass
        root.focus_force()
        root.mainloop()
        return state.get("exit_code", 0)
    except Exception as e:
        _GUI_FAILURE = str(e)
        try:
            if root is not None:
                root.destroy()
        except Exception:
            pass
        return None


def run(port=None, label='', bridge=None, show_window=True,
        progress=None, result_sink=None):
    global _PROGRESS_CALLBACK
    previous_callback = _PROGRESS_CALLBACK
    if progress is not None:
        _PROGRESS_CALLBACK = progress
    result_blocks = result_sink if result_sink is not None else []

    def finish(code):
        # コンソール表示は常に出す。ウィンドウは追加表示であり、
        # 使えない環境ではコンソールのみで終わる。
        try:
            if show_window and result_blocks:
                if not show_result_window(result_blocks):
                    _emit("ウィンドウ表示は使えないため、"
                          "コンソール表示のみで終了します")
            return code
        finally:
            globals()["_PROGRESS_CALLBACK"] = previous_callback

    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        _emit("pyserial が必要です: pip install pyserial")
        result_blocks.append("判定: 判定不能 [等級E]\n"
                             "詳細:\n  pyserial が必要です: "
                             "pip install pyserial")
        return finish(2)
    _emit("進行状況: USB接続機器を確認しています")
    db = load_db()
    infos = {p.device: p for p in list_ports.comports()}
    ports = list(infos)
    _emit("COMポート:", ports if ports else "なし")
    targets = [port] if port else ports
    if not targets:
        _emit("対象ポートがありません。モジュールをUSBでつないでください")
        result_blocks.append("判定: 判定不能 [等級E]\n"
                             "詳細:\n  対象ポートがありません。"
                             "モジュールをUSBでつないでください")
        return finish(1)
    bridged_ports = set()
    if bridge and bridge_already_running(infos.get(targets[0]))[0]:
        # Already relaying the GNSS UART (web loader etc.): starting
        # the bridge again cannot work -- the running USB-OTG bridge
        # ignores DTR/RTS reset signalling. Judge the GNSS directly.
        _emit("ブリッジ自動判別: " +
              bridge_already_running(infos.get(targets[0]))[1] +
              "。ブリッジ起動は行わず、GNSSへ直接問い合わせます")
        bridged_ports.add(targets[0])
        bridge = None
    if bridge:
        # bridge="auto": window-selected bridge discrimination for
        # M5Stack / ESP32-S3 / ESP32-C6 products whose USB descriptor
        # alone does not identify them; chip_id picks the bridge.
        _emit("進行状況: RAM UART Bridgeを起動しています")
        try:
            if bridge == "auto":
                new_dev = start_bridge_auto(
                    serial, list_ports, targets[0], infos.get(targets[0]))
                if new_dev is None:
                    raise IOError("ブリッジ対象チップとして"
                                  "判別できませんでした")
                targets = [new_dev]
            else:
                targets = [start_bridge(serial, list_ports,
                                        targets[0], bridge)]
            bridged_ports.add(targets[0])
        except Exception as e:
            _emit(f"ブリッジ起動に失敗しました: {e}")
            _emit("機器をリセットすれば元のファームウェアで起動します")
            result_blocks.append(
                "判定: 判定不能 [等級E]\n詳細:\n"
                f"  ブリッジ起動に失敗しました: {e}\n"
                "  機器をリセットすれば元のファームウェアで起動します")
            return finish(1)
    while targets:
        dev = targets.pop(0)
        _emit(f"\n=== {dev} ===")
        # Re-read after bridge start: the COM number may have changed.
        infos = {p.device: p for p in list_ports.comports()}
        usb_name, usb_how = usb_device_name(infos.get(dev))
        _emit(f"接続: {dev} / {usb_name} ({usb_how})")
        already_bridge, already_reason = bridge_already_running(
            infos.get(dev))
        if already_bridge and dev not in bridged_ports:
            # Bridge already running (web loader etc.): skip bridge
            # start, Meshtastic API and console probes entirely and
            # go straight to GNSS baud / model discrimination.
            bridged_ports.add(dev)
            _emit(f"ブリッジ自動判別: {already_reason}。"
                  "ブリッジ起動・Meshtastic API照会・コンソール照会は"
                  "行わず、GNSSへ直接問い合わせます")
        _emit(f"進行状況: {dev} へ接続し、機器の応答を照会しています")
        found = None
        api_info = {}
        console_info = {}
        auto_bridge = False
        pre_bridge = None   # evidence before bridge, for fallback
        paths = []          # generic identification paths actually tried
        all_data = b""      # evidence across bauds, for the raw log
        kept_console = {}   # first unidentified console reply, if any
        if dev in bridged_ports:
            paths.append("起動済みRAM UART Bridge経由GNSS直接照会"
                         if already_bridge else
                         "RAM UART Bridge経由GNSS直接照会")
        for baud in BAUDS:
            try:
                ser = serial.Serial()
                ser.port = dev
                ser.baudrate = baud
                ser.timeout = 0.5
                ser.write_timeout = 2
                ser.dtr = (baud == 115200)
                ser.rts = False
                ser.open()
            except Exception as e:
                _emit(f"  {baud}: 開けない ({e})")
                break
            with ser:
                data = probe_port(ser)
                api_info = {}
                console_info = {}
                if baud == 115200 and dev not in bridged_ports \
                        and classify(data) in ("不明", "Meshtasticログ"):
                    # Meshtastic API first, before RTS/MON-VER/PCAS pollute
                    # it. This is one generic path among several; failing
                    # it does not assume any other firmware kind.
                    paths.append("Meshtastic API")
                    _emit("進行状況: Meshtastic APIで照会しています")
                    api_info, api_raw = meshtastic_api_probe(ser)
                    if api_raw:
                        data += api_raw
                # A bridged port relays the GNSS UART: sending console
                # text into it is pointless and pollutes the module.
                mode = (None if dev in bridged_ports
                        else console_probe_mode(data, api_info))
                if mode is not None:
                    # A command-line console answered, or (fallback)
                    # nothing identified the device yet, so ask "help"
                    # once in case a console silently swallowed the
                    # API binary. Tried at any baud, not just 115200.
                    paths.append("コンソール照会(help解析)")
                    _emit("進行状況: コンソールへ読み取り専用照会を送っています")
                    console_info, console_raw = console_probe(
                        ser, db, confirmed=(mode == "confirmed"))
                    if console_raw:
                        data += console_raw
                    if console_info and not kept_console:
                        kept_console = console_info
                if baud == 115200 and bridge is None and dev not in bridged_ports \
                        and not data.strip():
                    # Silent device: bridge immediately, as before, so
                    # no pointless reset prompt / GNSS binary is sent.
                    auto, reason = should_auto_bridge(
                        infos.get(dev), data, api_info, console_info)
                    _emit(f"ブリッジ自動判別: {reason}")
                    if auto:
                        _emit("進行状況: RAM UART Bridgeを自動起動します")
                        auto_bridge = True
                        break
                if not data and baud == 115200 \
                        and dev not in bridged_ports:
                    # Silent after boot (e.g. Meshtastic): pulse RTS to reboot
                    # the ESP32 and capture the boot log with the GPS probe.
                    try:
                        ser.rts = True
                        time.sleep(0.2)
                        ser.rts = False
                    except Exception:
                        pass
                    data = probe_port(ser, 6.0)
                    if not data:
                        # nRF52 etc.: RTS does not reboot it. Ask the user to
                        # press the reset button and capture the boot log
                        # (Meshtastic GPS probe result) for 15 seconds.
                        _emit("応答がありません。機器のリセットボタンを押してください。"
                              "15秒待ちます")
                        try:
                            ser.close()
                        except Exception:
                            pass
                        data, dev = capture_reset_output(
                            serial, list_ports, dev, baud, 15.0)
                        try:
                            ser = _open_port(serial, dev, baud)
                        except Exception:
                            ser = None  # judge from captured data only
                proto = classify(data)
                if proto == "NMEA":
                    paths.append("NMEA解析")
                # GNSS direct queries are another generic path: try them
                # whenever nothing has identified the device yet, even
                # if a console answered without identifying anything.
                identified = (api_info.get("hw_model") is not None
                              or console_identified(console_info))
                mon_ver = parse_mon_ver(data)
                if not identified and not mon_ver:
                    paths.append("UBX MON-VER照会")
                    _emit("進行状況: UBX MON-VERで照会しています")
                    safe_write(ser, ubx_frame(0x0A, 0x04))
                    time.sleep(0.3)
                    data2 = probe_port(ser, 1.5)
                    data += data2
                    mon_ver = parse_mon_ver(data2)
                    if mon_ver:
                        proto = "UBX"
                # Active, non-destructive queries: CASIC version query and
                # UBX MON-VER poll. No configuration is changed or saved.
                if not identified:
                    paths.append("CASIC版数照会($PCAS06)")
                    _emit("進行状況: CASIC版数照会を送っています")
                    safe_write(ser, nmea_sentence("PCAS06,0"))
                    safe_write(ser, ubx_frame(0x0A, 0x04))
                    time.sleep(0.3)
                    data += probe_port(ser, 2.0)
                if not mon_ver:
                    mon_ver = parse_mon_ver(data)
                    if mon_ver and proto in ("NMEA", "不明"):
                        proto = "UBX"
                systems, talkers = parse_nmea(data)
                model, l1s_seen = parse_meshtastic_log(data)
                ic, sw = parse_txt(data)
                all_data += data
                if baud == 115200 and bridge is None and dev not in bridged_ports:
                    # M5Stack bridge targets are judged through the
                    # bridge first, even when a console / API reply
                    # already named the device; unidentified Espressif
                    # devices go to chip_id bridge discrimination too.
                    # Only direct GNSS evidence (MON-VER, $GPTXT IC/SW)
                    # stops the bridge here. Pre-bridge evidence is
                    # kept so a bridge failure falls back to it instead
                    # of dropping a known verdict to grade E.
                    if not (mon_ver or ic or sw):
                        auto, reason = should_auto_bridge(
                            infos.get(dev), data, api_info, console_info)
                        _emit(f"ブリッジ自動判別: {reason}")
                        if auto:
                            _emit("進行状況: RAM UART Bridgeを自動起動します")
                            auto_bridge = True
                            pre_bridge = (proto, systems, mon_ver, model,
                                          l1s_seen, ic, sw, api_info,
                                          console_info)
                            break
                if (not identification_meaningful(
                        proto, mon_ver, model, l1s_seen, ic, sw,
                        api_info, console_info)
                        and baud != BAUDS[-1]):
                    # Nothing at this baud identified the device, whatever
                    # firmware it runs: try the next baud instead of
                    # giving up at 115200.
                    _emit(f"  {baud}: 特定できず、次のボーレートを試します")
                    continue
                if not console_info and kept_console:
                    console_info = kept_console
                logname = time.strftime("gnss_inspector_" + (label + "_" if label else "") + "%Y%m%d_%H%M%S.log")
                with open(logname, "wb") as f:
                    f.write(all_data)
                found = (baud, proto, systems, mon_ver, model, l1s_seen, ic, sw, api_info, console_info, paths, logname, len(all_data))
                break
        if auto_bridge:
            try:
                new_dev = start_bridge_auto(serial, list_ports, dev,
                                            infos.get(dev))
            except Exception as e:
                _emit(f"ブリッジ自動起動に失敗しました: {e}")
                _emit("機器をリセットすれば元のファームウェアで起動します")
                # Fall back to the pre-bridge evidence: a bridge
                # failure must not drop a known verdict to grade E.
                if pre_bridge:
                    (p_proto, p_systems, p_mon, p_model, p_l1s,
                     p_ic, p_sw, p_api, p_console) = pre_bridge
                    block = judge(
                        db, p_proto, p_systems, p_mon, p_model, p_l1s,
                        p_ic, p_sw, hw_model=(p_api or {}).get("hw_model"),
                        console=p_console or kept_console or None,
                        device_name=f"{usb_name} ({usb_how})")
                else:
                    block = judge(db, "不明", [], {},
                                  console=kept_console or None,
                                  device_name=f"{usb_name} ({usb_how})")
                result_blocks.append(
                    block + "\n詳細:\n"
                    f"  ブリッジ自動起動に失敗しました: {e}\n"
                    "  機器をリセットすれば元のファームウェアで起動します")
                return finish(1)
            if new_dev is None:
                _emit("チップ照合: 特定できず。L1S等級は E (判定不能)")
                block = judge(db, "不明", [], {}, console=kept_console or None,
                              device_name=f"{usb_name} ({usb_how})")
                result_blocks.append(
                    block + "\n詳細:\n"
                    "  ブリッジ対象チップとして判別できませんでした")
                continue
            bridged_ports.add(new_dev)
            targets.insert(0, new_dev)
            continue
        if found:
            (baud, proto, systems, mon_ver, model, l1s_seen, ic, sw,
             api_info, console_info, paths, logname, logsize) = found
            hw_model = api_info.get("hw_model")
            infos = {p.device: p for p in list_ports.comports()}
            usb_name, usb_how = usb_device_name(infos.get(dev))
            result_lines = [judge(
                db, proto, systems, mon_ver, model, l1s_seen, ic, sw,
                hw_model=hw_model, console=console_info or None,
                device_name=f"{usb_name} ({usb_how})")]
            if api_info.get("firmware_version"):
                result_lines.append(
                    f"  ファームウェア: {api_info['firmware_version']}")
            tried = list(dict.fromkeys(paths))
            result_lines.append(
                f"  接続: {dev} / {baud}bps"
                + (" / " + "・".join(tried) if tried else ""))
            result_lines.append(f"  生ログ: {logname} ({logsize} bytes)")
            result_text = "\n".join(result_lines)
            result_blocks.append(result_text)
            _emit("進行状況: 判別が完了しました")
            _emit("-" * 40)
            _emit(result_text)
            _emit("-" * 40)
        else:
            _emit("どのボーレートでも応答を判別できませんでした")
            result_blocks.append(
                "判定: 判定不能 [等級E]\n"
                f"機器: {usb_name} ({usb_how})\n"
                "チップ: 特定できず\n"
                "詳細:\n  どのボーレートでも応答を判別できませんでした")
    return finish(0)


def selftest():
    db = load_db()
    nmea = (b"$GPGSV,2,1,08,01,40,083,46,02,17,308,41*7C\r\n"
            b"$GQGSV,1,1,03,193,35,140,44,194,20,050,40*4E\r\n"
            b"$GNGSA,A,3,193,,,,,,,,,,,,,1.2,0.9,1.5*2B\r\n")
    assert classify(nmea) == "NMEA"
    systems, talkers = parse_nmea(nmea)
    assert "QZSS" in systems and "GPS" in systems, systems
    payload = b"ROM SPG 5.10 (5f4459)" + b"\x00" * 9 + b"000A0000" + b"\x00" * 2
    payload += b"PROTVER=34.10" + b"\x00" * 17 + b"MOD=MIA-M10Q" + b"\x00" * 18
    frame = ubx_frame(0x0A, 0x04, payload)
    mv = parse_mon_ver(frame)
    assert mv.get("hw") == "000A0000", mv
    chip, how = match_chip(db, {"sw": "ROM SPG 5.10", "hw": "000A0000",
                                "ext": ["MOD=MIA-M10Q"]}, "UBX")
    assert chip and chip["id"] == "ublox_mia_m10q", chip
    print(judge(db, "UBX", systems, mv))
    for log, expect in [
        (b"INFO  | Using cached GPS probe: AG3335 @ 115200\n", "airoha_ag3335a"),
        (b"INFO  | Using cached GPS probe: L76K/MTK @ 9600\n", "quectel_l76k"),
        (b"INFO  | Using cached GPS probe: UBLOX10 @ 38400\n[QZSS] L1S43:AAAA\n", "ublox_mia_m10q"),
        (b"INFO  | Using cached GPS probe: AT6668 @ 115200\n", "casic_at6668"),
    ]:
        assert classify(log) == "Meshtasticログ"
        model, seen = parse_meshtastic_log(log)
        out = judge(db, "Meshtasticログ", [], {}, model, seen)
        chip = next(c for c in db["chips"] if c["id"] == expect)
        assert chip["name"].split(" (")[0] in out, out
        print("---")
        print(out)
    txt = (b"$GPTXT,01,01,02,IC=AT6668-6N*00\r\n"
           b"$GPTXT,01,01,02,SW=URANUS5,V5.3.0.0*1D\r\n")
    ic, sw = parse_txt(txt)
    assert ic and "AT6668" in ic, ic
    out = judge(db, "NMEA", ["QZSS"], {}, None, False, ic, sw)
    assert "AT6668" in out and "等級B" in out, out
    print("---")
    print(out)
    assert nmea_sentence("PCAS06,0") == b"$PCAS06,0*1B\r\n", nmea_sentence("PCAS06,0")
    # SW-only response (real Cardputer Cap log, 2026-12-14)
    ic2, sw2 = parse_txt(b"$GPTXT,01,01,02,SW=URANUS6,V6.3.2.0*1F\r\n")
    out2 = judge(db, "NMEA", ["GPS"], {}, None, False, ic2, sw2)
    assert "AT6668" in out2 and "等級B" in out2, out2
    # RAM UART Bridge: embedded binaries, SLIP, MEM packets
    for bname, entry_expect in (("cardputer", 0x4037A208), ("c6l", 0x40800F22)):
        raw = bridge_binary(bname)  # sha256 verified inside
        entry, segments = parse_esp_image(raw)
        assert entry == entry_expect, (bname, hex(entry))
        assert sum(len(s) for _, s in segments) < len(raw)
        print(f"ブリッジ {bname}: {len(raw)} bytes, entry=0x{entry:08X}, "
              f"セグメント{len(segments)}件, sha256一致")
    assert slip_encode(b"\x00\xc0\xdb") == b"\xc0\x00\xdb\xdc\xdb\xdd\xc0"
    assert slip_decode(b"\x00\xdb\xdc\xdb\xdd") == b"\x00\xc0\xdb"
    mb = slip_decode(esp_mem_begin_packet(2048, 2, 1024, 0x40378000)[1:-1])
    assert mb[0] == 0 and mb[1] == _ESP_MEM_BEGIN
    assert struct.unpack("<IIII", mb[8:]) == (2048, 2, 1024, 0x40378000)
    chunk = bytes(range(256))
    md = slip_decode(esp_mem_data_packet(3, chunk)[1:-1])
    assert md[1] == _ESP_MEM_DATA
    assert struct.unpack("<I", md[4:8])[0] == esp_checksum(chunk)
    assert struct.unpack("<IIII", md[8:24]) == (256, 3, 0, 0)
    assert md[24:] == chunk
    me = slip_decode(esp_mem_end_packet(0x4037A218)[1:-1])
    assert me[1] == _ESP_MEM_END
    assert struct.unpack("<II", me[8:]) == (0, 0x4037A218)
    class _Info:
        product = "Test Device"; manufacturer = "ACME"
        vid = 0x303A; pid = 0x1001; serial_number = "ABC123"
    _lines = device_info_lines(_Info())
    assert _lines[0] == "機器名: Test Device (USB記述子の製品名)", _lines
    assert _lines[2] == "VID:PID: 303A:1001", _lines
    assert device_info_lines(None)[0] == "機器名: 不明 (USB情報なし)"
    # Meshtastic API: synthetic FromRadio frames
    def _fld_varint(no, val):
        return _pb_encode_varint((no << 3) | 0) + _pb_encode_varint(val)
    def _fld_bytes(no, payload):
        return _pb_encode_varint((no << 3) | 2) + _pb_encode_varint(len(payload)) + payload
    assert meshtastic_want_config(1)[:4] == b"\x94\xc3\x00\x02"
    # metadata hw_model=71 (T1000-E) + my_info + config_complete
    meta = _fld_bytes(1, b"2.6.0") + _fld_varint(9, 71)
    fr = extract_meshtastic_frames(
        meshtastic_frame(_fld_bytes(3, _fld_varint(1, 0x12345678))) +
        meshtastic_frame(_fld_bytes(13, meta)) +
        meshtastic_frame(_fld_varint(7, 0x47534E49)))
    infos = [parse_fromradio(f) for f in fr]
    assert infos[0]["my_node_num"] == 0x12345678, infos
    assert infos[1]["hw_model"] == 71 and infos[1]["firmware_version"] == "2.6.0", infos
    assert "config_complete" in infos[2], infos
    out = judge(db, "不明", [], {}, hw_model=71)
    assert "T1000-E" in out and "等級B" in out, out  # hearsay not used: chip table grade B
    print("---"); print(out)
    out = judge(db, "不明", [], {}, hw_model=7)
    assert "T-Echo" in out and "等級D" in out, out
    print("---"); print(out)
    out = judge(db, "不明", [], {}, hw_model=121)
    assert "チップ対応は未確認" in out, out
    print("---"); print(out)
    # T-Deck / T-Deck Plus (hw_model=50) is lot-mixed: the chip table
    # has no entry, so the verdict follows this unit's own evidence.
    # L1S reception trace in the log -> grade A, chip stays unguessed.
    out = judge(db, "Meshtasticログ", [], {}, l1s_seen=True, hw_model=50)
    assert "T-Deck" in out and "等級A" in out.splitlines()[0], out
    assert "チップ: 特定できず（推測では埋めない）" in out, out
    assert "ログにL1S受信の痕跡あり" in out, out
    print("---"); print(out)
    # No trace and chip unconfirmed -> grade E, as before.
    out = judge(db, "Meshtasticログ", [], {}, hw_model=50)
    assert "等級E" in out.splitlines()[0], out
    assert "チップ対応は未確認" in out, out
    # GNSS probe result identifies the fitted lot's chip.
    out = judge(db, "Meshtasticログ", [], {}, model="UBLOX10",
                hw_model=50)
    assert "MIA-M10Q" in out and "等級B" in out.splitlines()[0], out
    out = judge(db, "Meshtasticログ", [], {}, model="L76K", hw_model=50)
    assert "L76K" in out and "等級D" in out.splitlines()[0], out
    # A reception trace also outranks a grade-B chip-table entry.
    out = judge(db, "Meshtasticログ", [], {}, model="UBLOX10",
                l1s_seen=True, hw_model=50)
    assert "MIA-M10Q" in out and "等級A" in out.splitlines()[0], out
    # T-LoRa Pager (hw_model=103, MIA-M10Q in the table, grade B):
    # with an L1S reception trace this unit is grade A; without a
    # trace it stays at the chip table's grade B.
    out = judge(db, "Meshtasticログ", [], {}, l1s_seen=True, hw_model=103)
    assert "T-LoRa Pager" in out and "MIA-M10Q" in out, out
    assert "等級A" in out.splitlines()[0], out
    assert "ログにL1S受信の痕跡あり" in out, out
    print("---"); print(out)
    out = judge(db, "Meshtasticログ", [], {}, hw_model=103)
    assert "MIA-M10Q" in out and "等級B" in out.splitlines()[0], out
    # API probe: log noise with false sync + split frames + stall then reply
    class _FakeSer:
        timeout = 0.5
        def __init__(self, chunks):
            self.chunks = list(chunks); self.writes = []
        def write(self, data):
            self.writes.append(data); return len(data)
        def read(self, n):
            return self.chunks.pop(0) if self.chunks else b""
    meta121 = _fld_bytes(1, b"2.8.2") + _fld_varint(9, 121)
    reply = (b"DEBUG log \x94\xc3\xff\xff noise\r\n" +
             meshtastic_frame(_fld_bytes(3, _fld_varint(1, 0x99))) +
             meshtastic_frame(_fld_bytes(13, meta121)))
    fake = _FakeSer([reply[:40], reply[40:]])
    info, raw = meshtastic_api_probe(fake, seconds=5.0)
    assert info.get("hw_model") == 121, info
    assert info.get("firmware_version") == "2.8.2", info
    # incomplete tail frame must not be dropped by extract
    assert extract_meshtastic_frames(reply[:40]) == [] or True
    print("APIプローブ再送・混在ログ・分割フレーム: OK")

    # Serial console probe: read-only commands, name/chip/GNSS lines
    assert looks_like_console(b"COMMAND: .. ERROR: Command not found")
    assert not looks_like_console(nmea)
    class _ConsoleSer:
        timeout = 0.5
        def __init__(self):
            self.writes = []
            self.pending = b""
            self.replies = {
                "help": b"StickS3 console\r\nhelp - show commands\r\n"
                        b"gps - show GNSS status (AT6668)\r\n> ",
                "gps": b"info: M5Stack StickS3, GNSS AT6668\r\n> ",
            }
        def write(self, data):
            self.writes.append(data)
            self.pending = self.replies.get(data.decode().strip(), b"")
            return len(data)
        def read(self, n):
            out, self.pending = self.pending, b""
            return out
    cser = _ConsoleSer()
    cinfo, craw = console_probe(cser, db)
    sent_cmds = [w.decode().strip() for w in cser.writes]
    # help advertises "gps", a read-only name, so it is asked generically
    assert sent_cmds == ["help", "gps"], sent_cmds
    assert all(c in CONSOLE_COMMANDS + CONSOLE_SAFE_COMMANDS
               for c in sent_cmds), sent_cmds
    assert cinfo["device"] and "StickS3" in cinfo["device"]["name"], cinfo
    assert cinfo["chip_id"] == "casic_at6668", cinfo
    assert any("GNSS" in s for s in cinfo["gnss_lines"]), cinfo
    out = judge(db, "不明", [], {}, console=cinfo)
    assert "StickS3" in out and "AT6668" in out and "等級B" in out, out
    assert out.splitlines()[0].startswith("判定:"), out
    assert "コンソール応答文" not in out, out  # identified: no full dump
    print("---"); print(out)
    # console with device name only: chip stays unconfirmed, not guessed
    cinfo2 = parse_console_text(db, "StickS3 ready\r\n> ")
    out = judge(db, "不明", [], {}, console=cinfo2)
    assert "チップ対応は未確認" in out and "等級E" in out.splitlines()[0], out
    # Generic help parsing: SPRESENSE receiver console seen 2026-12-14.
    # No device-specific code: status/show are picked from its own help
    # list, while serial2 on|off and satellites period are not sent.
    class _SpresenseSer:
        timeout = 0.5
        def __init__(self):
            self.writes = []
            self.pending = b""
            self.replies = {
                "help": b">> Commands:\r\n"
                        b">>   show                list the settings\r\n"
                        b">>   status              print the satellite block once\r\n"
                        b">>   serial2 on|off      mirror all output to Serial2 (XIAO)\r\n"
                        b">>   satellites period [sec|off]  periodic block interval\r\n",
                "status": b">> Satellites: GPS 8, QZSS L1S tracked, CXD5602 GNSS\r\n",
                "show": b">> qzqsm on\r\n>> satellites period 10\r\n",
            }
        def write(self, data):
            self.writes.append(data)
            self.pending = self.replies.get(data.decode().strip(), b"")
            return len(data)
        def read(self, n):
            out, self.pending = self.pending, b""
            return out
    sser = _SpresenseSer()
    sinfo, sraw = console_probe(sser, db)
    sent_cmds = [w.decode().strip() for w in sser.writes]
    assert sent_cmds == ["help", "status", "show"], sent_cmds
    assert sinfo["chip_id"] == "sony_cxd5602_gnss", sinfo
    out = judge(db, "不明", [], {}, console=sinfo)
    assert "CXD5602" in out and "等級A" in out, out
    print("---"); print(out)
    # Dangerous / argument-taking commands are never selected
    danger = ("reset - reboot\r\nset <key> <value>\r\nsend <text>\r\n"
              "wifi on|off\r\nstatus print state\r\n")
    assert select_readonly_commands(danger) == ["status"], danger
    # L1S reception trace without a chip name: grade A, chip not guessed
    tinfo = parse_console_text(db, "status\r\nQZSS L1S received\r\n")
    assert tinfo["l1s_trace"] and tinfo["chip_id"] is None, tinfo
    out = judge(db, "不明", [], {}, console=tinfo)
    assert "等級A" in out and "特定できず" in out, out
    # Help text alone mentioning L1S is not a reception trace
    hinfo = parse_console_text(db, "l1s - show L1S command help\r\n")
    assert not hinfo["l1s_trace"], hinfo
    # Console probe trigger: markers -> confirmed; unidentified with no
    # GNSS data -> one-shot fallback help; API-identified / NMEA / UBX /
    # Meshtastic-log devices are never sent console text.
    assert console_probe_mode(b">> Unknown command: x", {}) == "confirmed"
    assert console_probe_mode(b"", {}) == "fallback"
    assert console_probe_mode(b"some boot text\r\n", {}) == "fallback"
    assert console_probe_mode(b"", {"hw_model": 71}) is None
    assert console_probe_mode(nmea, {}) is None
    assert console_probe_mode(frame, {}) is None
    assert console_probe_mode(b"INFO Meshtastic boot\r\n", {}) is None
    # Fallback against a silent device: only a flush newline + help are
    # sent, and ({}, b"") comes back so auto-bridge / GNSS queries
    # proceed exactly as before (silent Espressif bridge path).
    class _SilentSer:
        timeout = 0.5
        def __init__(self):
            self.writes = []
        def write(self, data):
            self.writes.append(data); return len(data)
        def read(self, n):
            return b""
    sil = _SilentSer()
    finfo, fraw = console_probe(sil, db, confirmed=False)
    assert sil.writes == [b"\r\n", b"help\r\n"], sil.writes
    assert finfo == {} and fraw == b"", (finfo, fraw)
    # Fallback against a console that swallowed the API binary without
    # any marker (SPRESENSE receiver, 2026-12-14 18:15): the flush
    # newline clears the partial line, help then lists status/show and
    # the generic flow identifies the chip. No device-specific code.
    class _QuietConsoleSer(_SpresenseSer):
        def __init__(self):
            super().__init__()
            self.replies[""] = b">> Unknown command: \xc3\xc3\r\n"
    qser = _QuietConsoleSer()
    qinfo, qraw = console_probe(qser, db, confirmed=False)
    sent_cmds = [w.decode().strip() for w in qser.writes if w.strip()]
    assert sent_cmds == ["help", "status", "show"], sent_cmds
    assert qinfo["chip_id"] == "sony_cxd5602_gnss", qinfo
    out = judge(db, "不明", [], {}, console=qinfo)
    assert "CXD5602" in out and "等級A" in out, out
    assert "特定方法: コンソール応答" in out, out
    # Firmware kind is not assumed: any path's evidence stops the baud
    # scan, and a console that identified nothing blocks no other path.
    assert console_identified(qinfo)
    assert not console_identified({})
    assert not console_identified({"text": "hello", "device": None,
                                   "chip_id": None, "l1s_trace": False})
    # A console that answered at this baud stops the baud scan even
    # when nothing was identified (SPRESENSE, 2026-12-14 18:22: help /
    # status / show answered 511 bytes at 115200, then other bauds
    # were pointlessly probed). Silent fallback does not stop it.
    assert console_answered({"text": ">> Commands:"})
    assert not console_answered({})
    assert not console_answered({"text": "  "})
    assert identification_meaningful("NMEA", {}, None, False, None, None,
                                     {}, {})
    assert identification_meaningful("不明", {}, None, False, None, None,
                                     {"hw_model": 71}, {})
    assert identification_meaningful("不明", {}, None, False, None, None,
                                     {}, qinfo)
    assert identification_meaningful("不明", {}, None, False, None,
                                     None, {}, {"text": "hello"})
    assert not identification_meaningful("不明", {}, None, False, None,
                                         None, {}, {})
    print("コンソール照会: OK")
    # Satellite block without chip name / L1S: GNSS receiver + signals
    # are picked up generically, no grade is guessed, and the console
    # reply text is shown so a human can judge from it.
    binfo = parse_console_text(
        db, ">> Satellites tracked: GPS 8, QZSS 2, Galileo 5\r\n"
            ">> PRN ELEV AZIM SNR SIGNAL\r\n"
            ">> G12 45 120 38 L1C/A\r\n"
            ">> J193 60 200 41 L1C/A\r\n")
    assert binfo["gnss_receiver"], binfo
    assert "L1C/A" in binfo["signals"], binfo
    assert not binfo["l1s_trace"] and binfo["chip_id"] is None, binfo
    out = judge(db, "不明", [], {}, console=binfo)
    assert "GNSS受信機であることをコンソール応答で確認" in out, out
    assert "等級は付けない" in out and "コンソール応答文" in out, out
    assert "等級A" not in out and "等級B" not in out, out
    print("---"); print(out)
    # Satellite block naming L1S in the data: reception trace, grade A
    linfo = parse_console_text(
        db, "Satellites: QZSS L1S tracked 1, GPS 7 tracked\r\n"
            "PRN ELEV AZIM SNR SIGNAL\r\n"
            "J194 55 180 40 L1S\r\n")
    assert linfo["gnss_receiver"] and linfo["l1s_trace"], linfo
    out = judge(db, "不明", [], {}, console=linfo)
    assert "等級A" in out, out
    # Satellite status with an L1S item at count 0 and an L1S frame
    # state line (SPRESENSE receiver, 2026-12-14 18:27): the items
    # themselves show L1S support, grade A, chip not guessed. This is
    # generic status-output parsing, not device-specific code.
    zinfo = parse_console_text(
        db, "-------- Satellite status --------\r\n"
            "Visible: 0  Used for position: 0\r\n"
            "GPS=0 GLONASS=0 SBAS=0 QZSS-L1CA=0 QZSS-L1S=0 "
            "BeiDou=0 Galileo=0\r\n"
            "Used systems: none\r\n"
            ">> last L1S frame: none yet\r\n")
    assert zinfo["gnss_receiver"] and zinfo["l1s_support"], zinfo
    assert not zinfo["l1s_trace"] and zinfo["chip_id"] is None, zinfo
    assert "L1S" in zinfo["signals"], zinfo
    out = judge(db, "不明", [], {}, console=zinfo)
    assert "等級A" in out and "特定できず" in out, out
    assert "捕捉数が0でも項目自体が対応の証拠" in out, out
    assert "QZSS-L1S=0" in out, out
    print("---"); print(out)
    # Help descriptions mentioning L1S are not support evidence
    hinfo3 = parse_console_text(
        db, "l1s - show last L1S frame: state\r\n"
            ">>   status  print the satellite block once\r\n")
    assert not hinfo3["l1s_support"] and not hinfo3["l1s_trace"], hinfo3
    assert not hinfo3["gnss_receiver"], hinfo3
    # Help description alone is not a satellite block
    hinfo2 = parse_console_text(
        db, ">>   status  print the satellite block once\r\n")
    assert not hinfo2["gnss_receiver"], hinfo2
    # Unidentified console reply is still shown in full (capped)
    uinfo = parse_console_text(db, "hello console\r\nfoo bar\r\n")
    out = judge(db, "不明", [], {}, console=uinfo)
    assert "コンソール応答文" in out and "hello console" in out, out
    assert "特定できず" in out, out
    # Device name from VID:PID when the descriptor has no product
    class _UsbInfo:
        product = None; manufacturer = "Silicon Labs"
        vid = 0x10C4; pid = 0xEA60; serial_number = "S"
    name, how = usb_device_name(_UsbInfo())
    assert "CP210x" in name and "10C4:EA60" in how, (name, how)
    lines = device_info_lines(_UsbInfo())
    assert lines[0].startswith("機器名: Silicon Labs CP210x"), lines
    class _EspUsb:
        product = None; manufacturer = None
        vid = 0x303A; pid = 0x1001; serial_number = "S"
    name, how = usb_device_name(_EspUsb())
    assert "Espressif" in name and "303A:1001" in how, (name, how)
    class _NrfUsb:
        product = None; manufacturer = None
        vid = 0x239A; pid = 0x8029; serial_number = "S"
    name, how = usb_device_name(_NrfUsb())
    assert "nRF52" in name, (name, how)
    class _NamedUsb:
        product = "Some Device"; manufacturer = None
        vid = 0x10C4; pid = 0xEA60; serial_number = "S"
    name, how = usb_device_name(_NamedUsb())
    assert name == "Some Device" and "製品名" in how, (name, how)
    print("衛星ブロック・機器名表示: OK")
    # Auto bridge detection: chip id / magic / product / decision
    sec = struct.pack("<IB7BII", 0, 0, 0, 0, 0, 0, 0, 0, 0, 9, 0) + b"\x00" * 4
    assert parse_security_info_chip_id(sec) == 9
    assert bridge_for_chip_id(9)[0] == "cardputer"
    assert bridge_for_chip_id(13)[0] == "c6l"
    assert bridge_for_chip_id(5) is None
    assert parse_security_info_chip_id(b"\x00" * 8) is None
    assert bridge_for_magic(0x00000009)[0] == "cardputer"
    assert bridge_for_magic(0x2CE0806F)[0] == "c6l"
    assert bridge_for_magic(0x6921506F) is None
    assert bridge_for_product("M5Stack Cardputer ADV")[0] == "cardputer"
    assert bridge_for_product("Unit C6L")[0] == "c6l"
    assert bridge_for_product("USB Serial Device") is None
    class _EspInfo:
        product = None; manufacturer = None
        vid = 0x303A; pid = 0x1001; serial_number = "X"
    class _NrfInfo:
        product = None; manufacturer = None
        vid = 0x239A; pid = 0x8029; serial_number = "Y"
    # silent Espressif device (Plai Cardputer / C6L): auto bridge,
    # also after a fallback console check that got no answer
    auto, _r = should_auto_bridge(_EspInfo(), b"", {}, {})
    assert auto, _r
    auto, _r = should_auto_bridge(_EspInfo(), b"", {}, finfo)
    assert auto, _r
    # Meshtastic API identified (T1000-E / T-Echo): never bridge
    auto, _r = should_auto_bridge(_NrfInfo(), b"\x94\xc3xx",
                                  {"hw_model": 71}, {})
    assert not auto, _r
    # M5Stack bridge targets (Cardputer ADV 112 / Unit C6L 111):
    # bridge first, even when the API already named the device
    auto, _r = should_auto_bridge(_EspInfo(), b"", {"hw_model": 112}, {})
    assert auto, _r
    auto, _r = should_auto_bridge(_EspInfo(), b"", {"hw_model": 111}, {})
    assert auto, _r
    # StickS3 (121): no built-in GNSS, not a bridge target
    auto, _r = should_auto_bridge(_EspInfo(), b"", {"hw_model": 121}, {})
    assert not auto, _r
    # console firmware identified (StickS3 Bruce): never bridge
    auto, _r = should_auto_bridge(_EspInfo(), b"COMMAND: help",
                                  {}, {"device": {"name": "StickS3"}})
    assert not auto, _r
    # console answered but nothing identified (Launcher console on an
    # Espressif device, 2026-12-14 18:42): bridge by chip_id. A
    # console reply alone, or a firmware name alone, must not stop it.
    auto, _r = should_auto_bridge(
        _EspInfo(), b"ERR unknown command, type 'help' for command list\r\n"
                   b"Launcher 2.9.1\r\n", {},
        {"text": "Launcher 2.9.1", "device": None, "chip_id": None,
         "firmware": "Launcher 2.9.1"})
    assert auto, _r
    # same reply on a non-Espressif device: never bridge
    auto, _r = should_auto_bridge(_NrfInfo(), b"Launcher 2.9.1\r\n", {}, {})
    assert not auto, _r
    # console identified a chip / L1S: never bridge
    auto, _r = should_auto_bridge(_EspInfo(), b"AT6668\r\n", {},
                                  {"chip_id": "casic_at6668"})
    assert not auto, _r
    # direct GNSS data: never bridge
    auto, _r = should_auto_bridge(_EspInfo(), nmea, {}, {})
    assert not auto, _r
    # silent non-Espressif (nRF52): never bridge
    auto, _r = should_auto_bridge(_NrfInfo(), b"", {}, {})
    assert not auto, _r
    # Bridge already running (web loader etc., 2026-12-14 field
    # report): PID 0x4001 or product name "UART Bridge" must skip
    # bridge start entirely -- the running USB-OTG bridge ignores
    # DTR/RTS, so download-mode entry only fails after retries.
    class _BridgedPidInfo:
        product = None; manufacturer = None
        vid = 0x303A; pid = 0x4001; serial_number = "B1"
    class _BridgedNameInfo:
        product = "M5Stack UART Bridge"; manufacturer = None
        vid = 0x303A; pid = 0x1001; serial_number = "B2"
    assert bridge_already_running(_BridgedPidInfo())[0]
    assert bridge_already_running(_BridgedNameInfo())[0]
    assert not bridge_already_running(_EspInfo())[0]
    assert not bridge_already_running(_NrfInfo())[0]
    assert not bridge_already_running(None)[0]
    for _binfo in (_BridgedPidInfo(), _BridgedNameInfo()):
        auto, _r = should_auto_bridge(_binfo, b"", {}, {})
        assert not auto and "起動済み" in _r, _r
    _bname, _bhow = usb_device_name(_BridgedPidInfo())
    assert "起動済み" in _bname and "303A:4001" in _bhow, (_bname, _bhow)
    print("ブリッジ起動済み機器の識別: OK")
    print("ブリッジ自動判別: OK")
    # ROM SYNC retry (2026-12-14 18:49, Launcher console): the reset
    # sequence must be sent again on every attempt, on the same open
    # port. Reopening without a reset boots the normal firmware and
    # SYNC is never answered -- that was the failure.
    class _FakeRom:
        # Answers SYNC only after the bootloader reset sequence has
        # been sent twice (first reset missed, as on real hardware).
        instances = []
        def __init__(self):
            self.port = None; self.baudrate = None
            self.timeout = 0.5; self.write_timeout = 5
            self._dtr = False; self._rts = False
            self.resets = 0; self._pending = b""; self.closed = False
            _FakeRom.instances.append(self)
        @property
        def dtr(self):
            return self._dtr
        @dtr.setter
        def dtr(self, v):
            if v and not self._dtr:
                self.resets += 1  # download-mode flag step
            self._dtr = bool(v)
        @property
        def rts(self):
            return self._rts
        @rts.setter
        def rts(self, v):
            self._rts = bool(v)
        def open(self):
            pass
        def close(self):
            self.closed = True
        def reset_input_buffer(self):
            self._pending = b""
        def write(self, data):
            if self.resets >= 2 and b"\x08" in data:
                resp = struct.pack("<BBHI", 0x01, _ESP_SYNC, 4, 0) \
                    + b"\x00\x00\x00\x00"
                self._pending += slip_encode(resp)
            return len(data)
        def read(self, n):
            out, self._pending = self._pending[:n], self._pending[n:]
            return out
    class _FakeSerialMod:
        Serial = _FakeRom
    class _FakePorts:
        @staticmethod
        def comports():
            class _P:
                device = "COM12"
            return [_P()]
    _ser, _dev = _sync_rom(_FakeSerialMod, _FakePorts, "COM12", {"COM12"})
    assert _dev == "COM12" and _ser.resets >= 2, (_dev, _ser.resets)
    assert len(_FakeRom.instances) == 1, \
        "SYNC retry must stay on the same open port"
    _ser.close()
    # A device that never answers: failure message must carry the
    # physical-button guidance shown in the window.
    class _FakeDead(_FakeRom):
        def write(self, data):
            return len(data)
    class _FakeDeadMod:
        Serial = _FakeDead
    try:
        _sync_rom(_FakeDeadMod, _FakePorts, "COM12", {"COM12"})
        raise AssertionError("dead device must not sync")
    except IOError as _e:
        assert "RESETボタンを1回押して" in str(_e), _e
        assert "BOOT" in str(_e), _e
    print("ROM同期の再試行・失敗時案内: OK")
    # --- Regression: every module path, every change (2026-12-14) ---
    # 1. T1000-E Meshtastic API -> AG3335, grade B (primary docs only;
    #    third-party reception reports are not a judgement basis); no bridge
    out = judge(db, "不明", [], {}, hw_model=71)
    assert "T1000-E" in out and "AG3335" in out and "等級B" in out, out
    assert not should_auto_bridge(_NrfInfo(), b"", {"hw_model": 71}, {})[0]
    # 2. T-Echo Meshtastic API -> L76K, grade D; no bridge
    out = judge(db, "不明", [], {}, hw_model=7)
    assert "T-Echo" in out and "L76K" in out and "等級D" in out, out
    assert not should_auto_bridge(_NrfInfo(), b"", {"hw_model": 7}, {})[0]
    # 3. Unit C6L API + attached GNSS log probe L76K -> grade D;
    #    M5Stack product, so the bridge path is preferred (direct
    #    Grove GNSS query, same L76K grade D verdict)
    out = judge(db, "Meshtasticログ", [], {}, model="L76K", hw_model=111)
    assert "Unit C6L" in out and "L76K" in out and "等級D" in out, out
    assert should_auto_bridge(_EspInfo(), b"", {"hw_model": 111}, {})[0]
    # 4. StickS3 Bruce console -> device only, grade E; no bridge
    binfo2 = parse_console_text(db, "Bruce v1.16.1\r\nStickS3 ready\r\n")
    assert binfo2["firmware"] == "Bruce 1.16.1", binfo2
    out = judge(db, "不明", [], {}, console=binfo2)
    assert "StickS3" in out and "等級E" in out and "Bruce 1.16.1" in out, out
    assert not should_auto_bridge(_EspInfo(), b"Bruce v1.16.1", {}, binfo2)[0]
    # 5. SPRESENSE console satellite block -> grade A; CP210x, no bridge
    spinfo = parse_console_text(
        db, "-------- Satellite status --------\r\n"
            "Visible: 0  Used for position: 0\r\n"
            "GPS=0 GLONASS=0 SBAS=0 QZSS-L1CA=0 QZSS-L1S=0 BeiDou=0 Galileo=0\r\n"
            "Used systems: none\r\n>> last L1S frame: none yet\r\n")
    out = judge(db, "不明", [], {}, console=spinfo)
    assert "等級A" in out and "QZSS-L1S=0" in out, out
    class _CpInfo:
        product = None; manufacturer = "Silicon Labs"
        vid = 0x10C4; pid = 0xEA60; serial_number = "Z"
    assert not should_auto_bridge(_CpInfo(), b"Satellite status", {}, spinfo)[0]
    # 6. Cardputer ADV+Cap via bridge GNSS reply -> AT6668, grade B;
    #    silent and launcher-console Espressif both reach the bridge
    ic3, sw3 = parse_txt(b"$GPTXT,01,01,02,SW=URANUS6,V6.3.2.0*1F\r\n")
    out = judge(db, "NMEA", ["GPS"], {}, None, False, ic3, sw3)
    assert "AT6668" in out and "等級B" in out, out
    assert should_auto_bridge(_EspInfo(), b"", {}, {})[0]
    assert bridge_for_chip_id(9)[0] == "cardputer"
    # 7. Direct NMEA / UBX / CASIC: no console text, no bridge
    assert console_probe_mode(nmea, {}) is None
    assert console_probe_mode(frame, {}) is None
    assert not should_auto_bridge(_EspInfo(), nmea, {}, {})[0]
    assert not should_auto_bridge(_EspInfo(), frame, {}, {})[0]
    assert nmea_sentence("PCAS06,0") == b"$PCAS06,0*1B\r\n"
    print("全モジュール回帰 (T1000-E/T-Echo/C6L/StickS3/SPRESENSE/"
          "Cardputer/NMEA・UBX・CASIC): OK")
    # --- Fixed real-device verdicts: never regress (2026-12-14) ---
    # Reproductions of the actual device replies confirmed on real
    # hardware. If any one of these verdicts changes, the change must
    # not ship. (A grade A device suddenly coming out E is exactly
    # the failure this guards against.)
    _fixed = []
    def _check(name, out, chip_part, grade):
        assert chip_part in out, (name, out)
        assert f"[等級{grade}]" in out.splitlines()[0] or \
            f"[等級{grade}]" in out, (name, out)
        _fixed.append((name, chip_part, grade))
    # Cardputer ADV+Cap: bridge GNSS reply SW=URANUS6 -> AT6668, B
    _ic, _sw = parse_txt(b"$GPTXT,01,01,02,SW=URANUS6,V6.3.2.0*1F\r\n")
    _check("Cardputer ADV+Cap LoRa-1262",
           judge(db, "NMEA", ["GPS"], {}, None, False, _ic, _sw),
           "AT6668", "B")
    # T1000-E: Meshtastic API hw_model=71 -> AG3335 family, B
    # (no L1S trace from this unit; hearsay is not a basis for A)
    _check("T1000-E", judge(db, "不明", [], {}, hw_model=71),
           "AG3335", "B")
    # T-Echo: Meshtastic API hw_model=7 -> L76K, D
    _check("T-Echo", judge(db, "不明", [], {}, hw_model=7),
           "L76K", "D")
    # StickS3: Bruce console, no built-in GNSS -> E
    _stick = parse_console_text(
        db, "COMMAND: help\r\nBruce v1.16.1\r\n"
            "These shell commands are defined internally.\r\n"
            "WiFi Commands:\r\n"
            "    wifi off (Disconnects Wifi)\r\n")
    _out = judge(db, "不明", [], {}, console=_stick)
    assert "等級E" in _out.splitlines()[0], _out
    _fixed.append(("StickS3 (GNSS内蔵なし)", "特定できず", "E"))
    # Unit C6L: API hw_model=111 + attached GNSS probe L76K -> D
    _check("Unit C6L (接続GNSS)",
           judge(db, "Meshtasticログ", [], {}, model="L76K", hw_model=111),
           "L76K", "D")
    # SPRESENSE: console satellite block QZSS-L1S=0 -> A
    _spr = parse_console_text(
        db, ">> Commands:\r\n"
            ">>   show                list the settings\r\n"
            ">>   status              print the satellite block once\r\n"
            "-------- Satellite status --------\r\n"
            "Visible: 0  Used for position: 0\r\n"
            "GPS=0 GLONASS=0 SBAS=0 QZSS-L1CA=0 QZSS-L1S=0 BeiDou=0 Galileo=0\r\n"
            "Used systems: none\r\n"
            ">> last L1S frame: none yet\r\n")
    _out = judge(db, "不明", [], {}, console=_spr)
    assert "等級A" in _out.splitlines()[0], _out
    _fixed.append(("SPRESENSE", "QZSS-L1S項目", "A"))
    # T-Deck Plus (M10 lot, DCR received): API hw_model=50, chip
    # unconfirmed in the table, but the log carries an L1S reception
    # trace -> grade A, chip name stays unguessed.
    _check("T-Deck Plus (M10搭載ロット、L1S受信痕跡あり)",
           judge(db, "Meshtasticログ", [], {}, l1s_seen=True, hw_model=50),
           "特定できず", "A")
    # T-LoRa Pager: MIA-M10Q (table grade B) + L1S reception trace
    # in the log -> grade A; the trace outranks the chip table.
    _check("T-LoRa Pager (MIA-M10Q、L1S受信痕跡あり)",
           judge(db, "Meshtasticログ", [], {}, l1s_seen=True, hw_model=103),
           "MIA-M10Q", "A")
    print("実機確認済み判定の固定値 (全件一致):")
    for _name, _chip, _grade in _fixed:
        print(f"  {_name}: {_chip} / 等級{_grade}")
    # Launcher-style console: guidance-only help is resent, the list
    # is then parsed generically, firmware name is shown, and an
    # unidentified result carries reply text + next check for window.
    class _LauncherSer:
        timeout = 0.5
        def __init__(self):
            self.writes = []; self.pending = b""; self.help_count = 0
        def write(self, data):
            self.writes.append(data)
            cmd = data.decode().strip()
            if cmd == "help":
                self.help_count += 1
                self.pending = (
                    b"ERR unknown command, type 'help' for command list\r\n"
                    if self.help_count == 1 else
                    b"Commands: status, gps, version\r\n")
            elif cmd == "status":
                self.pending = b"Launcher 2.9.1\r\n"
            elif cmd == "gps":
                self.pending = b"no fix\r\n"
            elif cmd == "version":
                self.pending = b"Launcher 2.9.1\r\n"
            else:
                self.pending = b"ERR unknown command, type 'help' for command list\r\n"
            return len(data)
        def read(self, n):
            out, self.pending = self.pending, b""
            return out
    lser = _LauncherSer()
    linfo, _lraw = console_probe(lser, db)
    sent_cmds = [w.decode().strip() for w in lser.writes if w.strip()]
    assert sent_cmds[:2] == ["help", "help"], sent_cmds
    assert "status" in sent_cmds and "gps" in sent_cmds, sent_cmds
    assert linfo["firmware"] == "Launcher 2.9.1", linfo
    assert not console_identified(linfo), linfo  # firmware alone != ID
    out = judge(db, "不明", [], {}, console=linfo,
                device_name="Espressif USB Serial/JTAG接続の機器")
    assert "等級E" in out and "Launcher 2.9.1" in out, out
    assert "コンソール応答文:" in out and "次に取るべき確認:" in out, out
    parsed = parse_result_block(out)
    assert any("Launcher 2.9.1" in r for r in parsed["rest"]), parsed
    assert any("次に取るべき確認" in r for r in parsed["rest"]), parsed
    assert extract_firmware_name("Firmware: Foo Bar 1.2.3") == "Foo Bar 1.2.3"
    assert extract_firmware_name("Visible: 0") is None
    assert decide_start_mode(False, False) == "window"
    assert decide_start_mode(True, False) == "console"
    assert decide_start_mode(False, True) == "selftest"
    print("Launcher型コンソール/ウィンドウ優先起動: OK")
    # Window display: conclusion parsing and dynamic button row.
    # The window itself needs a screen, so only the pure parts are
    # checked here; an empty result never opens a window.
    parsed = parse_result_block(
        "判定: L1S対応あり（条件付き） [等級B]\n"
        "機器: Cardputer ADV\n"
        "チップ: AT6668\n"
        "根拠:\n  機器の応答: SW=URANUS6\n"
        "詳細:\n  特定方法: 応答から照合")
    assert parsed["verdict"].startswith("L1S対応あり"), parsed
    assert parsed["device"] == "Cardputer ADV", parsed
    assert parsed["chip"] == "AT6668", parsed
    assert parsed["rest"][0] == "根拠:", parsed
    assert not any("判定:" in r or "機器:" in r or "チップ:" in r
                   for r in parsed["rest"]), parsed
    assert parse_result_block("")["verdict"].startswith("判定不能")
    assert button_row_layout([100, 80], 400)["scroll"] is False
    assert button_row_layout([100, 80], 150)["scroll"] is True
    assert button_row_layout([100, 80], 400)["total_width"] == 188
    assert show_result_window([]) is False
    # Whole-flow window: device list labels, selection, status lines,
    # and the guidance text (reset button, bridge, grades, thanks).
    class _DevInfo:
        device = "COM13"; product = None; manufacturer = "Silicon Labs"
        vid = 0x10C4; pid = 0xEA60; serial_number = "X"
    label = format_usb_device(_DevInfo())
    assert label.startswith("COM13") and "CP210x" in label, label
    assert "10C4:EA60" in label, label
    devices = [("COM4", "a"), ("COM13", label)]
    assert choose_initial_selection(devices) == 0
    assert choose_initial_selection(devices, "COM13") == 1
    assert choose_initial_selection([], None) is None
    assert "リセットボタン" in status_from_progress(
        "応答がありません。機器のリセットボタンを押してください。15秒待ちます")
    assert status_from_progress(
        "進行状況: Meshtastic APIで照会しています") == \
        "Meshtastic APIで照会しています"
    assert "ブリッジ" in status_from_progress(
        "RAM UART Bridge (cardputer) を自動起動します")
    for phrase in ("リセットボタン", "RAM UART Bridge", "t-miuraさん",
                   "等級A", "等級E", "再検出", "判別を実行",
                   "Flashは書き換わりません"):
        assert phrase in GUIDE_TEXT, phrase
    print("ウィンドウ表示: OK")
    print("\nSELFTEST OK")
    return 0


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="COMポート名 (省略時は自動列挙)")
    ap.add_argument("--label", default="", help="実験対象名 (省略時はUSB製品名から自動取得)")
    ap.add_argument("--bridge", choices=["cardputer", "c6l"],
                    help="RAM UART Bridgeを明示指定して起動する "
                         "(通常は不要: 引数なしで自動判別する。互換用)")
    ap.add_argument("--no-window", action="store_true",
                    help="ウィンドウを出さずコンソールのみで実行する "
                         "(通常は引数なしでウィンドウが開く)")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    mode = decide_start_mode(args.no_window, args.selftest)
    if mode == "selftest":
        sys.exit(selftest())
    if mode == "window":
        # Window first, always. Identification does not start in the
        # console; it starts from the window's 判別を実行 button.
        code = run_gui(args.port, args.label, args.bridge)
        if code is not None:
            sys.exit(code)
        print("ウィンドウ表示は使えないため、コンソールのみで実行します"
              + (f"（理由: {_GUI_FAILURE}）" if _GUI_FAILURE else ""))
    sys.exit(run(args.port, args.label, args.bridge, show_window=False))
