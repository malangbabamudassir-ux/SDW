
import subprocess
import time
import sys
import pysoem
import platform

class NetworkManager:
    """
    Manages network interface detection and configuration for EtherCAT.
    """
    
    def __init__(self):
        self.interfaces = self.get_interfaces()

    def get_interfaces(self):
        """Get a list of available network interfaces."""
        if platform.system() == "Windows":
             # On Windows, PySOEM find_adapters works well
             return [a.name for a in pysoem.find_adapters()]
        
        # On Linux, list /sys/class/net
        try:
            result = subprocess.run(['ls', '/sys/class/net'], capture_output=True, text=True)
            if result.returncode == 0:
                interfaces = result.stdout.strip().split()
                # Filter out loopback and wireless
                return [iface for iface in interfaces if iface != 'lo' and not iface.startswith('wlan')]
        except:
             pass
        return ['eth0']

    def setup_interface(self, ifname):
        """Configures the interface (Linux only): UP, Promiscuous, No IP."""
        if platform.system() != "Linux":
            return True

        print(f"  [Network] Configuring {ifname}...")
        try:
            # 1. Bring UP
            subprocess.run(f"sudo ip link set {ifname} up", shell=True, check=True)
            
            # 2. Promiscuous Mode (Critical for capturing EtherCAT frames)
            subprocess.run(f"sudo ip link set {ifname} promisc on", shell=True, check=True)
            
            # 3. Flush IP (Optional, prevents OS interference, but maybe risky if SSH is on it)
            # We skip flushing IP if asking for 'eth0' as it might kill SSH.
            # Only flush if the user knows what they are doing. 
            # safe logic: Do not flush. EtherCAT works fine with IP address present usually.
            
            return True
        except Exception as e:
            print(f"  [Network] setup failed for {ifname}: {e}")
            return False

    def scan_for_slaves(self, specific_ifname=None):
        """
        Scans interfaces for EtherCAT slaves.
        If specific_ifname is provided, tries that first.
        Otherwise, tries all available interfaces.
        Returns (ifname, slave_count) tuple.
        """
        
        candidates = []
        if specific_ifname:
            candidates.append(specific_ifname)
        
        # Add others if auto-scanning
        all_ifaces = self.get_interfaces()
        for iface in all_ifaces:
             if iface not in candidates:
                  candidates.append(iface)
        
        print(f"  [Scanner] Candidates: {candidates}")

        for ifname in candidates:
            # Safe safeguard: Don't scan interfaces that look like Wifi
            if "wlan" in ifname or "wifi" in ifname: continue

            print(f"  [Scanner] Probing {ifname}...")
            
            # Ensure it is up
            self.setup_interface(ifname)
            
            try:
                master = pysoem.Master()
                master.open(ifname)
                
                # Try simple config init
                found = master.config_init()
                
                if found > 0:
                    print(f"  [Scanner] ✅ SUCCESS! Found {found} slaves on {ifname}")
                    master.close()
                    return ifname, found
                else:
                    master.close()
            except Exception as e:
                print(f"  [Scanner] Failed to probe {ifname}: {e}")
        
        return None, 0
