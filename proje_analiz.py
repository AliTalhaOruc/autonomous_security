import os
import xml.etree.ElementTree as ET

def analiz_et(workspace_yolu):
    src_yolu = os.path.join(workspace_yolu, 'src')
    if not os.path.exists(src_yolu):
        print(f"Hata: {src_yolu} dizini bulunamadı! Lütfen çalışma alanınızın ana dizininde çalıştırın.")
        return

    print("=" * 60)
    print(f"ROS 2 PROJE ANALİZ RAPORU: {workspace_yolu}")
    print("=" * 60)

    toplam_paket = 0
    
    # src altındaki tüm klasörleri tara
    for root, dirs, files in os.walk(src_yolu):
        if 'package.xml' in files:
            toplam_paket += 1
            pkg_xml_yolu = os.path.join(root, 'package.xml')
            pkg_adi = os.path.basename(root)
            
            print(f"\n📦 Paket Adı: [ {pkg_adi} ]")
            print(f"   Konum: {root}")
            
            # package.xml içindeki bağımlılıkları oku
            try:
                tree = ET.parse(pkg_xml_yolu)
                root_elem = tree.getroot()
                
                depend_etiketleri = ['depend', 'exec_depend', 'build_depend', 'build_export_depend', 'test_depend']
                bagimliliklar = set()
                
                for etiket in depend_etiketleri:
                    for dep in root_elem.findall(etiket):
                        if dep.text:
                            bagimliliklar.add(dep.text.strip())
                
                if bagimliliklar:
                    print("   🔗 package.xml Bağımlılıkları:")
                    for d in sorted(bagimliliklar):
                        print(f"      - {d}")
                else:
                    print("   🔗 Bağımlılık bulunamadı.")
            except Exception as e:
                print(f"   ⚠️ package.xml okunurken hata oluştu: {e}")

            # Python (.py) dosyalarındaki import edilen kütüphaneleri tara
            python_kutuphaneleri = set()
            for subroot, _, subfiles in os.walk(root):
                for file in subfiles:
                    if file.endswith('.py'):
                        py_dosya_yolu = os.path.join(subroot, file)
                        try:
                            with open(py_dosya_yolu, 'r', encoding='utf-8', errors='ignore') as f:
                                for satir in f:
                                    satir = satir.strip()
                                    if satir.startswith('import ') or satir.startswith('from '):
                                        python_kutuphaneleri.add(satir)
                        except:
                            pass
            
            if python_kutuphaneleri:
                print("   🐍 Python Kodlarında Kullanılan Kütüphaneler (Özet):")
                # Sadece ana importları gösterelim
                for pk in sorted(python_kutuphaneleri)[:15]: # Fazla kalabalık olmaması için ilk 15
                    print(f"      {pk}")
                if len(python_kutuphaneleri) > 15:
                    print(f"      ... ve {len(python_kutuphaneleri) - 15} tane daha.")
            
            print("-" * 60)

    print(f"\nToplam taranan ROS 2 paketi sayısı: {toplam_paket}")

if __name__ == '__main__':
    # Bulunduğunuz dizini baz alır
    mevcut_dizin = os.getcwd()
    analiz_et(mevcut_dizin)
