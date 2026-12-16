# Tek bir hedef izi: bir sensorun yerel takipcisinden ya da fuzyondan.
# Tum degerler header.frame_id cercevesinde (her zaman "world").
#
# Durum vektoru (sabit hiz modeli): [x, y, vx, vy]  (m, m, m/s, m/s)
# Kovaryans: 4x4, satir oncelikli (row-major), ayni sirayla.

uint8 TENTATIVE=0    # yeni, henuz dogrulanmadi
uint8 CONFIRMED=1    # yeterince guncellendi, fuzyona girer
uint8 COASTING=2     # son taramada eslesmedi, tahminle surduruluyor

std_msgs/Header header          # stamp: durumun gecerli oldugu an
uint32 id                       # kaynak icinde benzersiz iz kimligi
string source                   # "lidar", "camera", "thermal" ya da "fused"
string class_id                 # "person", "object", "hot", "cold", "" (bilinmiyor)
uint8 status

float64[4] state                # [x, y, vx, vy]
float64[16] covariance          # 4x4 row-major

builtin_interfaces/Time last_update   # son olcum guncellemesinin zamani
uint32 hits                     # toplam guncelleme sayisi
float64 confidence              # 0..1 (yerel: hits'e gore, fuzyon: kaynak guvenilirligi)

# Sadece fuzyon izlerinde: bu izi olusturan yerel izler, "lidar:3" biciminde
string[] members
