"""
Trafik yönetimi: düğüm rezervasyonu.

Her robot rotasındaki düğümleri sırayla rezerve ediyor; bir düğümü aynı anda
tek robot tutabiliyor. Robot ancak rezerve ettiği son düğüme kadar gidebiliyor
(allowed_index). Arkada kalan düğümler bırakılıyor. Duran robot (istasyonda,
parkta) bulunduğu düğümü tutmaya devam ediyor.

Şeritler tek yönlü olduğu için karşılıklı kilitlenme sadece kollarda olabilir.
Kol ağzındaki şerit düğümü "beklenmez" düğüm: robot orada ancak bir sonraki düğümü
de alabiliyorsa durabilir. Aksi halde kolun içindeki robot çıkamıyor, ağızdaki robot
giremiyordu (simde üç robot bir rafın önünde kilitlendi).

Kilitlenme: robotların birbirini beklediği döngü (A, B'nin tuttuğu düğümü; B de
A'nınkini bekliyor). Zaman aşımıyla değil, bekleme grafındaki döngüyle tespit
ediliyor (find_wait_cycles); çözümü filo yöneticisi veriyor (döngüdeki bir robot
ayırmalarını bırakıp başka yoldan gidiyor ya da geri çekiliyor).

Yalçın OLGAÇ
"""


class TrafficManager:

    def __init__(self, lookahead=2, no_wait=()):
        self.lookahead = lookahead        # mevcut düğümün ötesinde kaç düğüm ayrılsın
        self.no_wait = set(no_wait)       # üzerinde beklenmeyecek düğümler (kol ağızları)
        self.owner = {}                   # düğüm -> robot

    def holder(self, node):
        return self.owner.get(node)

    def hold(self, robot, node):
        """Robot bir düğümde duruyor (park, istasyon): düğümü bırakma."""
        if self.owner.get(node) in (None, robot):
            self.owner[node] = robot
            return True
        return False

    def release_all(self, robot, keep=()):
        for node in [n for n, r in self.owner.items() if r == robot and n not in keep]:
            del self.owner[node]

    def update(self, robot, path, current_index):
        """
        Robotun rotadaki ilerlemesine göre rezervasyonları günceller.

        path: rota düğümleri, current_index: robotun en son ulaştığı düğüm.
        Dönüş: robotun gidebileceği son düğüm indeksi.
        """
        if not path:
            return 0
        current_index = max(0, min(current_index, len(path) - 1))
        # arkada kalanları bırak (mevcut düğüm hariç)
        keep = set(path[current_index:])
        self.release_all(robot, keep=keep)
        self.owner[path[current_index]] = robot
        # İleriye doğru rezerve et. lookahead dolduktan sonra da, son alınan düğüm
        # beklenmez (kol ağzı) ise bir sonraki bekleme yapılabilir düğüme kadar devam:
        # art arda kol ağızları olan şeritte (B_15.5, B_13.5) robot yoksa hiç kıpırdamıyordu.
        allowed = current_index
        i = current_index + 1
        while i < len(path):
            if i - current_index > self.lookahead and path[allowed] not in self.no_wait:
                break
            if self.owner.get(path[i]) not in (None, robot):
                break
            self.owner[path[i]] = robot
            allowed = i
            i += 1
        # zincir yarıda kaldıysa (son alınan düğüm hâlâ kol ağzıysa) zincire hiç girme:
        # robot ağızda beklerse kolun içindekini hapseder
        while (allowed > current_index and allowed < len(path) - 1
               and path[allowed] in self.no_wait):
            if path[allowed] not in path[current_index:allowed]:
                del self.owner[path[allowed]]
            allowed -= 1
        # izin verilmeyen ileri düğümleri tutma (başkası kullanabilsin). Rota aynı
        # düğümden iki kez geçebiliyor (istasyon kolu: B_1.5 -> AKTARMA-2 -> B_1.5);
        # robotun şu an tuttuğu düğümler, ileride tekrar geçse bile bırakılmamalı.
        # (Bu hata simde iki robotu bir kolda burun buruna kilitledi.)
        holding = set(path[current_index:allowed + 1])
        for node in path[allowed + 1:]:
            if node not in holding and self.owner.get(node) == robot:
                del self.owner[node]
        return allowed

    def blocked_by(self, robot, path, allowed_index):
        """Robot bekliyorsa önündeki düğümü tutan robot (yoksa None)."""
        if allowed_index + 1 < len(path):
            other = self.owner.get(path[allowed_index + 1])
            if other not in (None, robot):
                return other
        return None

    def snapshot(self):
        return dict(self.owner)


def find_wait_cycles(waits):
    """
    waits: robot -> beklediği robot (beklemiyorsa yok). Bekleme grafındaki döngüleri
    döndürür; her döngü robot listesi, döngüde bir kez geçiyor.
    """
    cycles, seen = [], set()
    for start in waits:
        if start in seen:
            continue
        path, index = [], {}
        node = start
        while node in waits and node not in index and node not in seen:
            index[node] = len(path)
            path.append(node)
            node = waits[node]
        if node in index:                       # yolun içinde kendine döndü: döngü
            cycles.append(path[index[node]:])
        seen.update(path)
    return cycles
