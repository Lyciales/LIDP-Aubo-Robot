<?xml version='1.0' encoding='UTF-8'?>
<Project Type="Project" LVVersion="26008000">
	<Property Name="NI.LV.All.SaveVersion" Type="Str">26.0</Property>
	<Property Name="NI.LV.All.SourceOnly" Type="Bool">true</Property>
	<Item Name="My Computer" Type="My Computer">
		<Property Name="server.app.propertiesEnabled" Type="Bool">true</Property>
		<Property Name="server.control.propertiesEnabled" Type="Bool">true</Property>
		<Property Name="server.tcp.enabled" Type="Bool">false</Property>
		<Property Name="server.tcp.port" Type="Int">0</Property>
		<Property Name="server.tcp.serviceName" Type="Str">My Computer/VI Server</Property>
		<Property Name="server.tcp.serviceName.default" Type="Str">My Computer/VI Server</Property>
		<Property Name="server.vi.callsEnabled" Type="Bool">true</Property>
		<Property Name="server.vi.propertiesEnabled" Type="Bool">true</Property>
		<Property Name="specify.custom.address" Type="Bool">false</Property>
		<Item Name="Controls" Type="Folder">
			<Item Name="button.ctl" Type="VI" URL="../Controls/button.ctl"/>
			<Item Name="queueItem.ctl" Type="VI" URL="../Controls/queueItem.ctl"/>
			<Item Name="robotState.ctl" Type="VI" URL="../Controls/robotState.ctl"/>
		</Item>
		<Item Name="subVI" Type="Folder">
			<Item Name="aubo_buildpathline.vi" Type="VI" URL="../SubVIs/aubo_buildpathline.vi"/>
			<Item Name="aubo_command.vi" Type="VI" URL="../SubVIs/aubo_command.vi"/>
			<Item Name="aubo_connect.vi" Type="VI" URL="../SubVIs/aubo_connect.vi"/>
			<Item Name="aubo_disconnect.vi" Type="VI" URL="../SubVIs/aubo_disconnect.vi"/>
			<Item Name="aubo_formatpose.vi" Type="VI" URL="../SubVIs/aubo_formatpose.vi"/>
			<Item Name="aubo_readstate.vi" Type="VI" URL="../SubVIs/aubo_readstate.vi"/>
		</Item>
		<Item Name="aubo_main.vi" Type="VI" URL="../aubo_main.vi"/>
		<Item Name="Dependencies" Type="Dependencies"/>
		<Item Name="Build Specifications" Type="Build"/>
	</Item>
</Project>
